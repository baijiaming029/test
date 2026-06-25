以下是 `onboard/lidar/` 的完整分析（159 个源文件，含 hesai/livox/robosense/ouster/vehicle_model 等子模块）：

---

## 1. 线程管理

### 1.1 线程原语汇总

| 原语 | 位置 | 用途 |
|---|---|---|
| `std::thread` | `spin_publisher_module`, `lidar_hardware_log_listener` | 专用 UDP 接收线程、硬件日志转发 |
| `ThreadPool` (4线程) | `spin_publisher_module.h:407` | 拼帧、故障监听、监控任务 |
| `ParallelFor` | `spin_structs.cc`, `normal_estimation.cc` | 点云遍历/法向量并行 |
| `std::atomic` | `PacketRingBuffer`, `LidarHardwareLogListener` | SPSC 无锁环、停止标志 |
| `absl::Mutex` + `MutexLock` | `pose_history_`, Livox 队列 | 锁保护 pose 历史 |
| `absl::Notification` | `LidarFrameBuilder::stop_notification_` | 跨线程停止信号 |
| `absl::CondVar` | `livox/livox_driver` | 生产者-消费者 |
| `std::mutex` + `lock_guard` | `livox/lds*`, `lidar_http_client` | Livox SDK 全局锁 |
| `pthread_setschedparam(SCHED_RR)` | `spin_publisher_module.cc:490` | 接收线程实时调度 |
| `std::once_flag` / `call_once` | `lidar_http_client`, `intensity_util` | 一次性初始化 |

全模块**无 `detach()`**，均 join，符合 Google Style。

### 1.2 主线程架构（1 RT 接收线程 + 4 线程池）

```403:413:onboard/lidar/spin_publisher_module.h
  // Thread pool to run spin grabbing, publishing, fault listening and
  // long-running monitor tasks. The UDP receiver is intentionally NOT in
  // this pool: it has stricter latency requirements (sub-millisecond
  // wake-ups to drain the kernel socket buffer before it overflows) and
  // is therefore hosted on a dedicated std::thread that we can switch to
  // a real-time scheduling class without affecting other tasks.
  ThreadPool thread_pool_{4};

  // Dedicated receiver thread (lives outside thread_pool_ so we can
  // independently raise its scheduling class to SCHED_RR).
  std::thread receiver_thread_;
```

Stop/Join 生命周期管理规范（RAII，析构即停止）：

```2441:2464:onboard/lidar/spin_publisher_module.cc
void LidarFrameBuilder::Stop() {
  if (!stop_notification_.HasBeenNotified()) {
    stop_notification_.Notify();
  }
  if (receiver_thread_.joinable()) {
    receiver_thread_.join();
  }
  if (hardware_log_listener_ != nullptr) {
    hardware_log_listener_->Stop();
    hardware_log_listener_.reset();
  }
  thread_pool_.Drain();
}
```

### 1.3 SPSC 无锁环缓冲（设计亮点）

`alignas(64)` 消除 false sharing，acquire/release 内存序配对正确：

```74:164:onboard/lidar/spin_publisher_module.h
// Lock-free Single-Producer Single-Consumer ring buffer for LidarPackets.
class PacketRingBuffer {
  // ...
  alignas(64) std::atomic<size_t> write_idx_{0};
  alignas(64) std::atomic<size_t> read_idx_{0};
};
```

环满时 SCHED_RR 接收线程主动 yield，防止实时优先级反转死锁：

```1093:1099:onboard/lidar/spin_publisher_module.cc
          // CRITICAL under SCHED_RR: without this yield, the RT-promoted
          // receiver would starve the SCHED_OTHER publisher and the
          // pipeline would dead-lock with ring buffer permanently full.
          std::this_thread::sleep_for(std::chrono::microseconds(100));
```

### 1.4 线程安全问题（P0 — Livox 竞态）

`LivoxDriver::ReceivePacket` 在 SDK 回调线程写 `packets_`，但未持锁：

```107:122:onboard/lidar/livox/livox_driver.cc
    packet.data.resize(byte_count);
    std::copy(eth_packet->data, eth_packet->data + byte_count,
              packet.data.data());
    packets_.push_back(std::move(packet));   // ← 无锁写

    if (packets_.size() % num_packet_to_signal_ == 0) {
      absl::MutexLock lock(&mutex_);
      packets_to_swap_.reserve(...);
      for (auto& packet : packets_) {
        packets_to_swap_.push_back(std::move(packet));
      }
      packets_.clear();
      cond_var_.Signal();
    }
```

`packets_` 被 SDK 回调线程与消费者并发访问，属于 **UB / 数据竞争**。改法：全程在 `mutex_` 下操作，或换 lock-free queue。

---

## 2. 内存管理

### 2.1 智能指针使用（主路径良好）

| 模式 | 位置 | 评价 |
|---|---|---|
| `unique_ptr<LidarFrameBuilder>` | `spin_publisher_module.h:523` | 所有权清晰 |
| `shared_ptr<const PoseProto>` | 跨模块 pose 传递 | 合理共享语义 |
| `SpinRef = shared_ptr<Spin>` | `spin_structs.h:464` | SHM 引用计数 |
| `make_unique` 工厂 | `vehicle_model_factory`, `command_client_util` | 符合 C++17 |
| `unique_ptr<float[]>` | `normal_estimation.h:68-71` | 数组 RAII 正确 |

### 2.2 Placement new 无自定义 deleter（P0 — 确定性内存泄漏）

```249:251:onboard/lidar/spin_structs.h
  static std::unique_ptr<Spin> MakeSpin(LidarModel lidar_type) {
    return std::unique_ptr<Spin>(new (new char[SizeInBytes(lidar_type)])
                                     Spin(lidar_type));  // NOLINT
  }
```

`unique_ptr<Spin>` 默认 deleter 调用 `delete spin_ptr`，**只析构 `Spin` 对象，不回收底层 `char[]` 内存**。生产路径走 SHM，但测试/仿真/离线路径频繁调用 `MakeSpin`/`MakePointCloud`/`CopySpin`，确定性泄漏。

修复方案：
```cpp
struct SpinDeleter {
  void operator()(Spin* p) const {
    if (p) { char* mem = reinterpret_cast<char*>(p); p->~Spin(); delete[] mem; }
  }
};
using SpinPtr = std::unique_ptr<Spin, SpinDeleter>;
```

### 2.3 裸指针/C 风格残留

| 位置 | 代码 | 风险 |
|---|---|---|
| `vehicle_model_factory.cc:172` | `new absl::flat_hash_map<...>` 故意泄漏 | 进程级 singleton，可接受但可改 |
| `livox/lds_hub.cc:488-508` | `malloc`/`free` | C 风格，建议 `std::vector` 替代 |
| `lidar_http_client.cc:53` | `CURL*` 裸指针 | 同函数内 `curl_easy_cleanup`，OK |

`vehicle_model_factory.cc` 的故意泄漏可改为 function-local static（C++11 保证线程安全初始化）：

```cpp
// 改前
static const auto* const kFactoryByModel =
    new absl::flat_hash_map<VehicleModel, FactoryFn>{...};

// 改后
static const absl::flat_hash_map<VehicleModel, FactoryFn> kFactoryByModel{...};
```

### 2.4 RAII 遵守良好的示例

- `NormalEstimator` 析构释放 cuSOLVER/CUDA 资源（`normal_estimation.cc:158-171`）
- `LidarHardwareLogListener` 析构 → join + close socket
- `std::unique_ptr<FILE, decltype(&pclose)>` popen RAII（`spin_publisher_module.cc:135`）

### 2.5 容器选型

| 容器 | 场景 | 评价 |
|---|---|---|
| `std::vector` + `reserve` | 包缓冲、batch | 热路径首选，正确预分配 |
| `boost::circular_buffer` | `pose_history_`, 帧队列 | 固定容量，合适 |
| `frozen::make_map` | hesai 故障码表 | 编译期常量，零运行时分配 |
| `absl::flat_hash_map` | vehicle_model_factory | 性能更优 |
| `std::map` | `spin_builders_` | 雷达数量少（≤10），可接受；可换 `flat_hash_map` |

---

## 3. C++ 特性使用（标准：C++17，Google Style）

### 3.1 C++17 特性采用情况

| 特性 | 使用情况 | 典型位置 |
|---|---|---|
| `constexpr` | 广泛，超时/缓冲区/beam 常量全部 constexpr | `spin_publisher_module.cc:102-130` |
| `std::optional` | 有 | `spinning_lidar_driver.cc:66-72` |
| `std::variant` | 有 | `LidarDataRaw`, Livox handle/broadcast |
| `std::string_view` | 有 | 序列化/反序列化 |
| `if constexpr` | 有 | `spin_structs.h:355,376` 模板分支 |
| 结构化绑定 | 有 | `spin_structs.cc:180` `const auto [sin, cos]` |
| `enum class` | 有 | `LidarFrame::State`, Livox `CoordinateType` |
| `[[maybe_unused]]` | 有 | `lds_lidar.cc:40` |

### 3.2 移动语义

正确使用：
- 构造函数 `lidar_params_(std::move(lidar_params_))` — 避免 proto 深拷贝
- `Spin`/`PointCloud` 移动构造/赋值 `= delete`（防止 SHM 外误移动，设计正确）

冗余使用（无害）：
- `spin_util.cc:134` `return {std::move(points), std::move(intensities)};` — NRVO 已覆盖，move 多余

### 3.3 违反规范的用法

| 位置 | 问题 | 规范条目 |
|---|---|---|
| `livox/lds.h:88` | `volatile bool` 停止标志 | C++17 应用 `std::atomic<bool>` |
| `livox/livox_driver.cc:219` | `std::cout` debug 输出 | 禁止；应用 `QLOG` |
| `spin_structs.h:409` | `auto i = 0` 简单整型 | 团队规范倾向显式类型 `int` |

---

## 4. 优先改进清单

| 优先级 | 问题 | 改法 |
|---|---|---|
| **P0** | `MakeSpin`/`MakePointCloud` placement new 无 custom deleter → 内存泄漏 | 添加 `SpinDeleter`/`PointCloudDeleter` |
| **P0** | Livox `packets_` 无锁写入 → UB/数据竞争 | 全程加 `mutex_` 或用 lock-free queue |
| **P1** | `volatile bool` 停止标志 | 改为 `std::atomic<bool>` |
| **P1** | `livox/lds_hub.cc` `malloc`/`free` | 改为 `std::vector<DeviceInfo>` |
| **P1** | `vehicle_model_factory` 故意 raw `new` | 改为 function-local static |
| **P2** | `spin_builders_` 的 `std::map` | 换 `absl::flat_hash_map` |
| **P2** | `std::cout` debug 输出 | 改为 `QLOG(INFO)` |


基于代码的详细讲解：

---

## 一、线程设计

### 整体架构

```
┌──────────────────────────────────────────────────────┐
│  LiteModule 框架线程（"主线程"）                        │
│  · OnInit / OnSubscribeChannels / OnSetUpTimers       │
│  · UpdatePose 回调（写 pose_history_）                 │
│  · HandleAutonomyState 回调                           │
└──────────────┬───────────────────────────────────────┘
               │ 调用 LidarFrameBuilder::Start()
               ▼
┌──────────────────────────────────────────────────────┐
│  receiver_thread_  (std::thread，独立于线程池)          │
│  · UDP recvfrom 循环，写 PacketRingBuffer              │
│  · 提升到 SCHED_RR 实时调度                            │
└──────────────────────────────────────────────────────┘
               ↓ 写入（produce）
    ══════════════════════  SPSC ring buffer  ══════════

               ↑ 读取（consume）
┌──────────────────────────────────────────────────────┐
│  ThreadPool（4 线程，thread_pool_）                    │
│  槽位1: SpinPublisherThread — 拼帧、发布 SpinProto     │
│  槽位2: FaultMessageThread  — epoll 监听故障 UDP       │
│  槽位3: MonitorTask         — ATX 鉴权、周期日志       │
│  槽位4: (备用 / HardwareLogListener)                  │
└──────────────────────────────────────────────────────┘
```

### 谁是"主线程"

严格来说**没有业务意义上的主线程**，LiteModule 框架线程只负责启动和订阅。真正跑数据的是两类线程：

- **receiver_thread_**：数据入口，用 `std::thread` 独立创建，不进线程池
- **thread_pool_ 里的工作线程**：消费数据、拼帧、发布

```504:512:onboard/lidar/spin_publisher_module.cc
LidarFrameBuilder::LidarFrameBuilder(LidarParametersProto lidar_params,
                                     LiteModule* lite_module)
    : lidar_params_(std::move(lidar_params)),
      spin_processor_(lidar_params_),
      lite_module_(lite_module),
      command_client_(InitCommandClient(lidar_params_, lite_module)),
      lidar_ignore_table_(
          lidar_util::LidarIgnoreTable(lidar_params_.installation().lidar_id(),
                                       lite_module->GetRunParams())) {
```

### receiver_thread_ 为什么不进线程池

原因是**实时调度需求**：

```403:413:onboard/lidar/spin_publisher_module.h
  // Thread pool to run spin grabbing, publishing, fault listening and
  // long-running monitor tasks. The UDP receiver is intentionally NOT in
  // this pool: it has stricter latency requirements (sub-millisecond
  // wake-ups to drain the kernel socket buffer before it overflows) and
  // is therefore hosted on a dedicated std::thread that we can switch to
  // a real-time scheduling class without affecting other tasks.
  ThreadPool thread_pool_{4};

  // Dedicated receiver thread (lives outside thread_pool_ so we can
  // independently raise its scheduling class to SCHED_RR).
  std::thread receiver_thread_;
```

`receiver_thread_` 单独设置了 `SCHED_RR`（实时轮转调度），优先级设在可用范围的 60% 处——高于普通用户态 RT 任务，低于内核 softirq（UDP softirq 必须比它更高才能把包喂进 socket 缓冲区）：

```476:501:onboard/lidar/spin_publisher_module.cc
void SetCurrentThreadRtSchedRR(const char* thread_name_for_log) {
  const int min_pri = sched_get_priority_min(SCHED_RR);
  const int max_pri = sched_get_priority_max(SCHED_RR);
  // ...
  sp.sched_priority = min_pri + static_cast<int>((max_pri - min_pri) * 0.6);
  const int rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
```

如果放进线程池，提升整个 pool 的 RT 优先级会让故障监听、日志线程也变实时，反而破坏调度稳定性。

### 线程池（4个槽）具体做什么

```740:795:onboard/lidar/spin_publisher_module.cc
void LidarFrameBuilder::Start() {
  StartReceiverThread();             // 独立线程

  if (lidar_data_type_ == LDD_SPIN) {
    StartSpinPublisherThread();      // 槽位1：拼帧+发布
    MaybeStartFaultMessageListener();// 槽位2：故障消息
  } else {
    StartPointCloudPublisherThread();// 槽位1：点云拼帧
  }

  MaybeStartHardwareLogListener();   // 可选槽位

  ScheduleFuture(&thread_pool_, [=] {// 槽位3：monitor循环
    // ATX鉴权 + 周期日志
    while (!stop_notification_.HasBeenNotified()) {
      // get_command_settings_log_ 周期检查设置
      std::this_thread::sleep_for(3s);
    }
  });
}
```

---

## 二、SPSC 无锁队列

### 队列里装的是什么

```162:164:onboard/lidar/spin_publisher_module.h
  std::vector<LidarPacket> buffer_;
  alignas(64) std::atomic<size_t> write_idx_{0};
  alignas(64) std::atomic<size_t> read_idx_{0};
```

`buffer_` 是在**构造时一次性预分配**的 `LidarPacket` 数组，每个 slot 内的 `data` 向量也预 reserve 了 `kEthernetMtu` 字节：

```568:577:onboard/lidar/spin_publisher_module.cc
  // SPSC ring buffer: capacity = 8× batch size (power-of-2 rounded), giving
  // enough headroom so the receiver thread can keep writing while the
  // processing thread handles a full-spin publish spike.  All slots
  // pre-reserve kEthernetMtu so recvfrom() writes directly into them
  // (zero-copy).
  const size_t ring_capacity =
      static_cast<size_t>(min_num_packets_to_process_) * 32;
  packet_ring_buffer_ =
      std::make_unique<PacketRingBuffer>(ring_capacity, kEthernetMtu);
```

**关键设计**：`recvfrom` 直接写入 ring buffer 的 slot，无任何中间拷贝（zero-copy）。

### SPSC 为什么还需要无锁

SPSC 本身不需要互斥锁（只有一个生产者、一个消费者，无竞争），但仍然**必须**用 `atomic` + 正确的内存序，原因是：

**CPU 乱序执行和多核缓存一致性**。两个线程跑在不同核心上，如果不加内存屏障：
- 生产者写完数据、更新 `write_idx_`，消费者可能看到新的 `write_idx_` 但读到**旧的**包内容（写入操作被 CPU 重排到 idx 更新之后）
- 反过来消费者更新 `read_idx_`，生产者可能还看到旧值，误判队列已满

代码里的内存序选择非常精确：

```93:139:onboard/lidar/spin_publisher_module.h
  LidarPacket* AcquireWriteSlot() {
    const size_t write_pos = write_idx_.load(std::memory_order_relaxed); // 只有自己写，relaxed 够了
    if (write_pos - read_idx_.load(std::memory_order_acquire) >= capacity_) { // 要看消费者的最新 read_idx
      return nullptr;
    }
    return &buffer_[write_pos & mask_];
  }

  void CommitWrite(int count) {
    write_idx_.fetch_add(static_cast<size_t>(count), std::memory_order_release); // release：保证数据写完才发布 idx
  }

  int PeekBatch(const LidarPacket** ptrs, int max_count) const {
    const size_t read_pos = read_idx_.load(std::memory_order_relaxed);  // 只有自己读，relaxed
    const size_t write_pos = write_idx_.load(std::memory_order_acquire); // 要看生产者的最新 write_idx
    // ...
  }

  void AdvanceRead(int count) {
    read_idx_.fetch_add(static_cast<size_t>(count), std::memory_order_release); // release：消费完才推进 idx
  }
```

规律是：**谁发布 idx 用 release，谁观察对方 idx 用 acquire**，形成 acquire-release 配对，保证数据可见性。

`alignas(64)` 消除 false sharing：两个 atomic 放在不同 cache line，生产者更新 `write_idx_` 不会导致消费者的 cache line 失效，反之亦然。

---

## 三、unique_ptr 与 shared_ptr 的使用决策

代码中遵循一条清晰的规则：**所有权唯一用 `unique_ptr`，需要跨线程/跨生命周期共享用 `shared_ptr`**。

### unique_ptr 的三种典型场景

**场景1：模块级单一拥有资源**——整个 `LidarFrameBuilder` 生命周期内只有一个拥有者：

```385:422:onboard/lidar/spin_publisher_module.h
  std::unique_ptr<ShmMessage> next_new_lidar_frame_;   // 下一帧 SHM
  std::unique_ptr<LidarCommandClient> command_client_;  // 命令通道
  std::unique_ptr<LidarHardwareLogListener> hardware_log_listener_; // Geely 硬件日志
  std::unique_ptr<PacketRingBuffer> packet_ring_buffer_; // SPSC 环形缓冲
```

**场景2：正在拼帧的 SHM 帧**——拼好后会被 move 走，ownership 转移到发布侧：

```224:228:onboard/lidar/spin_publisher_module.h
  struct LidarFrameInBuild {
    std::unique_ptr<ShmMessage> lidar_frame;  // 所有权明确，拼完转移给发布层
    int num_published_scans = 0;
    int num_published_points = 0;
  };
```

**场景3：`SpinPublisherModule` 持有多个 builder**——map 完全拥有每个 builder：

```523:523:onboard/lidar/spin_publisher_module.h
  std::map<LidarId, std::unique_ptr<LidarFrameBuilder>> spin_builders_;
```

### shared_ptr 的三种典型场景

**场景1：跨线程传递 pose**——LiteModule 回调线程生产，`UpdatePose` 接收，`pose_history_` 内存储，publisher 线程消费。多个地方需要访问同一份 proto，生命周期不确定：

```181:181:onboard/lidar/spin_publisher_module.h
  void UpdatePose(std::shared_ptr<const PoseProto> pose);
```

```661:674:onboard/lidar/spin_publisher_module.cc
void LidarFrameBuilder::UpdatePose(
    std::shared_ptr<const PoseProto> pose) {
  absl::MutexLock lock(&pose_history_mutex_);
  // ...
  pose_history_.push_back({pose->timestamp(), VehiclePose(*pose)});
}
```

**场景2：已发布帧的日志 SHM**——同一帧要发布出去，同时还要保留用于日志记录，两者生命周期独立：

```527:529:onboard/lidar/spin_publisher_module.h
  std::map<LidarId, std::shared_ptr<ShmMessage>>
      current_log_spin_shm_per_lidar_;  // 日志侧持有引用
```

**场景3：全局内参 proto**——多个 builder 可能共享同一份内参，没有单一拥有者：

```530:530:onboard/lidar/spin_publisher_module.h
  std::shared_ptr<MultiLidarIntrinsicsProto> lidar_multi_intrinsics_ = nullptr;
```

### 决策对比表

| 场景 | 指针类型 | 理由 |
|---|---|---|
| 模块内单一资源（command_client, ring_buffer） | `unique_ptr` | 只有 `LidarFrameBuilder` 一个拥有者 |
| 正在构建中的 SHM 帧 | `unique_ptr` | 拼完就 move 走，所有权单向转移 |
| map 中管理多个 builder | `map<id, unique_ptr<...>>` | map 独占所有权，builder 不共享 |
| 跨线程传递 PoseProto | `shared_ptr<const T>` | 生产者/消费者生命周期解耦，`const` 保证线程安全 |
| 日志侧与发布侧共享帧 | `shared_ptr<ShmMessage>` | 两处都要用，谁先销毁都安全 |
| 多 builder 共用内参 | `shared_ptr<Proto>` | 多个 builder 同时持有，无明确单一拥有者 |

这个模块用了多个经典设计模式，层层叠加，每一层都有清晰的意图。

---

## 一、整体层次：模板方法模式（Template Method）

最外层的 `LiteModule` 框架规定了生命周期钩子，子类只填充内容：

```
LiteModule（抽象基类）定义骨架：
  OnInit()              ← 第一步：初始化资源
  OnSubscribeChannels() ← 第二步：订阅输入
  OnSetUpTimers()       ← 第三步：启动定时器/线程
```

`SpinPublisherModule` 继承后只实现这三个方法的"内容"，不控制调用顺序——调用顺序由框架固化。这就是模板方法：**父类定义算法骨架，子类填充步骤**。

```2586:2608:onboard/lidar/spin_publisher_module.cc
void SpinPublisherModule::OnInit() {
  // 收集所有雷达参数，为每个雷达创建一个 LidarFrameBuilder
  for (const auto& [lidar_id, lidar_params] : id_to_lidar_params_) {
    if (lidar_params.installation().enabled()) {
      spin_builders_[lidar_id] =
          std::make_unique<LidarFrameBuilder>(lidar_params, this);
    }
  }
}
```

---

## 二、LidarFrameBuilder 是什么思想

### 表面是 Builder，本质是 Active Object

表面上看名字叫 Builder，但它**不是** GoF 的 Builder 模式（Builder 模式的目的是分步构造复杂对象，构建完就交出去）。

`LidarFrameBuilder` 的本质是 **Active Object 模式**：

> 一个对象，自带线程，持续运行，把异步的 UDP 数据流变成同步的完整帧，然后发布出去。

它封装的是一个**完整的、有自己生命周期的执行体**：

```167:203:onboard/lidar/spin_publisher_module.h
class LidarFrameBuilder {
 public:
  explicit LidarFrameBuilder(LidarParametersProto lidar_params, LiteModule*);
  ~LidarFrameBuilder();    // ← 析构即停止所有线程
  void Start();            // ← 启动内部线程
  void Stop();             // ← 停止并 join
  void UpdatePose(...);    // ← 外部输入接口
  void UpdateAutonomyState(...);
  // ...没有 Build() 返回什么东西
};
```

没有 `Build()` 返回产物——它持续运行，副作用就是不断向 SHM 发布帧。

**Active Object 模式的核心三要素**：

| 要素 | 在 LidarFrameBuilder 里 |
|---|---|
| 自己的执行线程 | `receiver_thread_` + `thread_pool_` |
| 消息队列/缓冲区 | `PacketRingBuffer`（SPSC） |
| 对外暴露的接口是同步调用，内部异步执行 | `UpdatePose()`（框架线程调用，立刻返回；publisher 线程异步读取） |

---

## 三、SpinPublisherModule 与 LidarFrameBuilder 的关系：Facade + Composite

`SpinPublisherModule` 是外部世界的唯一入口，它把多个雷达的 `LidarFrameBuilder` 聚合起来，对外呈现为一个整体：

```2726:2731:onboard/lidar/spin_publisher_module.cc
void SpinPublisherModule::UpdatePose(
    std::shared_ptr<const PoseProto> pose) {
  for (auto& [_, spin_builder] : spin_builders_) {
    spin_builder->UpdatePose(pose);  // ← 广播给所有 builder
  }
}
```

```2759:2763:onboard/lidar/spin_publisher_module.cc
void SpinPublisherModule::Stop() {
  for (auto& [_, spin_builder] : spin_builders_) {
    spin_builder->Stop();  // ← 统一停止所有 builder
  }
}
```

这是两个模式的叠加：
- **Facade**：外部只和 `SpinPublisherModule` 打交道，不知道有几个雷达
- **Composite**：`spin_builders_` 是一组行为一致的对象，统一迭代操作

---

## 四、`SpinPublisherLoopCtx` 是什么思想

这个结构体体现了**循环不变量提取（Loop Invariant Hoisting）** 思想，更具体是 **Parameter Object 模式**：

```233:241:onboard/lidar/spin_publisher_module.h
  struct SpinPublisherLoopCtx {
    LidarId lidar_id;
    LidarModel lidar_type;
    int expected_num_scans_per_spin;
    std::vector<double> azimuth_offsets;
    std::vector<double> start_frames;
    double max_time_diff_to_extrapolate_scan_pose;
  };
```

publisher 线程循环 10 Hz 跑，每次迭代要用这些数据，但它们在整个线程生命周期内不变。把它们打包成一个 struct，**构造一次、传入所有 helper 函数**，避免每次循环重新计算或在函数参数列表里传七八个参数。

---

## 五、`LidarFrameInBuild` 是状态对象

```224:228:onboard/lidar/spin_publisher_module.h
  struct LidarFrameInBuild {
    std::unique_ptr<ShmMessage> lidar_frame;  // 正在累积的帧
    int num_published_scans = 0;
    int num_published_points = 0;
  };
```

结合 `boost::circular_buffer<LidarFrameInBuild> lidar_frames_in_build_{2}` 来看，这是**流水线（Pipeline）** 思想：同时最多有 2 帧在建，一帧"在建"、一帧"等待发布"，避免因为发布耗时导致丢帧。

---

## 六、模式全景图

```
┌─────────────────────────────────────────────────────────┐
│  LiteModule 框架（Template Method）                       │
│  OnInit → OnSubscribeChannels → OnSetUpTimers            │
│                                                          │
│  ┌──────────────────────────────────────────────────┐   │
│  │  SpinPublisherModule（Facade + Composite）        │   │
│  │  · 聚合 N 个 LidarFrameBuilder                   │   │
│  │  · 对外屏蔽"有几个雷达"的细节                      │   │
│  │                                                  │   │
│  │  ┌──────────────────────────────────────────┐   │   │
│  │  │  LidarFrameBuilder（Active Object）       │   │   │
│  │  │  · 自带线程：receiver + thread_pool       │   │   │
│  │  │  · 消息队列：PacketRingBuffer（SPSC）      │   │   │
│  │  │  · 对外同步接口：UpdatePose()             │   │   │
│  │  │                                          │   │   │
│  │  │  ┌────────────────────────────────────┐  │   │   │
│  │  │  │  SpinPublisherLoopCtx              │  │   │   │
│  │  │  │  （Parameter Object，循环不变量）   │  │   │   │
│  │  │  └────────────────────────────────────┘  │   │   │
│  │  │  ┌────────────────────────────────────┐  │   │   │
│  │  │  │  LidarFrameInBuild × 2             │  │   │   │
│  │  │  │  （Pipeline 流水线，双缓冲）         │  │   │   │
│  │  │  └────────────────────────────────────┘  │   │   │
│  │  └──────────────────────────────────────────┘   │   │
│  └──────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────┘
```

核心思想总结一句话：**用 Active Object 把"实时数据流"变成"离散的帧事件"，用 Facade+Composite 屏蔽多雷达复杂度，框架层用 Template Method 约束生命周期**。

基于代码中的 `CHECK_EQ`、常量定义和解析函数，各雷达的 UDP 包格式有完整记录。

---

## 一、LidarPacket 本身的结构

```66:69:onboard/lidar/spin_structs.h
struct LidarPacket {
  boost::container::vector<char> data;  // 原始 UDP payload（字节数组）
  double timestamp = 0.0;               // 接收时的系统时间（Unix 秒）
};
```

`data` 就是 `recvfrom` 收到的裸字节，**没有任何解析**。`timestamp` 是收到包时打的系统时间戳（后续会与包内自带时间戳对比/校准）。

---

## 二、缓冲区大小 vs 实际包大小

代码中用 `kEthernetMtu = 25000` 作为**接收缓冲区上限**，但各雷达实际包远小于这个值：

```108:125:onboard/lidar/spin_publisher_module.cc
constexpr int kEthernetMtu = 25000;            // recvfrom 缓冲区上限
constexpr size_t kHeSaiFaultMessageSize = 99;  // 禾赛故障消息包
constexpr size_t kPandarAtxpFaultMessageSize = 123;
constexpr size_t kRsEmxMiniFaultMessageSize = 748;
```

---

## 三、各厂商包格式

### 禾赛（Hesai / Pandar）系列

通用结构：`UDP Header + N个Block + Tail`

```
[ UDP Header (udp_header_size bytes) ]
[ Block_0 ][ Block_1 ] ... [ Block_N ]   ← N = num_blocks_per_packet
[ Tail/Info (info_size bytes)          ]
```

每个 Block 内：
```
[ Azimuth (2~3 bytes) ][ Channel_0 ][ Channel_1 ] ... [ Channel_M ]
                         每channel: range(2B) + intensity(1B) + ext(0~1B)
```

各型号的具体字段布局在代码里通过 `PandarPacketLayout` 记录：

```739:785:onboard/lidar/spinning_lidar_driver.cc
struct PandarPacketLayout {
  int hesai_tail_date_offset;       // Tail 内时间戳偏移
  int hesai_tail_ts_offset;         // 微秒字段偏移
  int hesai_year_offset;            // BCD 年份基准
  int hesai_azimuth_size;           // 方位角字节数
  int hesai_data_size_per_channel;  // 每 channel 字节数
};

// 各型号具体值：
// Pandar40M/40P/64:   azimuth=2B, per_channel=3B, tail_date_offset=16
// PandarQT:           azimuth=2B, per_channel=4B, tail_date_offset=18
// Pandar128:          azimuth=2B, per_channel=3B, tail_date_offset=36
// PandarAT128:        azimuth=3B, per_channel=4B, tail_date_offset=30
// PandarATL/ATX:      azimuth=2B, per_channel=4B, tail_date_offset=30
// PandarATXP:         azimuth=2B, per_channel=4B, tail_date_offset=23
```

**时间戳格式**（Tail 里）有两种，运行时通过首字节判断：

```122:150:onboard/lidar/spinning_lidar_driver.cc
// 格式1：BCD 编码日期（年月日时分秒各1字节）+ 微秒（4字节小端）
// 格式2：UTC 秒（4字节大端）+ 微秒（4字节）
// 区分方式：Tail[date_offset] == 0 → 格式2，否则格式1
```

---

### Ouster OS0/OS1

```207:233:onboard/lidar/spinning_lidar_driver.cc
// 每包固定 16 个 Azimuth Block，每个 Azimuth Block 结构：
// [ timestamp(8B, uint64, ns) ]
// [ measurement_id(2B) ]   ← 方位角 ID, 范围 0~1023 → 0~360°
// [ frame_id(2B) ]
// [ encoder_count(4B) ]    ← 未使用
// [ num_beams 个 DataBlock(12B 各) ]
//   DataBlock: range(4B, 低20bit有效) + intensity(2B) + ...
// [ status(4B) ]           ← 0xFFFFFFFF=Good, 0x0=Bad

constexpr int kNumAzimuthBlocks = 16;
constexpr int kHeaderSize = 16;   // per azimuth block
constexpr int kTailSize = 4;
constexpr int kDataBlockSize = 12;
// 总包大小 = 16 × (16 + num_beams×12 + 4)
```

代码里也有一个已知常量，OS1-128线束：

```37:37:onboard/lidar/ouster/os1.h
inline constexpr size_t kLidarPacketBytes = 24896;
```

---

### 速腾（RoboSense）系列

所有旋转型 RS 雷达**固定 1248 字节**：

```
// RS AIRY / RUBY_PLUS / BPEARL:
CHECK_EQ(packet.data.size(), 1248);

// 包结构：
// [ Header (header_size bytes) ]  ← 内含时间戳（偏移 20B）
// [ Block_0 ][ Block_1 ] ... [ Block_N ]
//   Block: [ Flag(2B) ][ Azimuth(2B, 大端×0.01°) ][ channels... ]
//          每channel: dist(2B 大端) + intensity(1B) = 3B

// RS EMX（面阵）：
CHECK_EQ(packet.data.size(), 812);

// RS EMX Mini：
CHECK_EQ(packet.data.size(), 820);
// 头部多 8B 标识：packet.data + 8 才是时间戳位置
```

---

## 四、包大小汇总表

| 雷达型号 | 包大小(bytes) | 块数/包 | 线束数 | 每 channel 大小 |
|---|---|---|---|---|
| Pandar40P/64 | ~1206 | 6块 | 40/64 | 3B |
| PandarQT | ~1208 | 4块 | 64 | 4B |
| Pandar128 | ~1086 | 2块 | 128 | 3B |
| PandarAT128 | ~874 | 2块 | 128 | 4B |
| PandarATX/ATL | ~900 | 2块 | 128 | 4B |
| PandarATXP | 配置决定 | 配置决定 | — | 4B |
| RS AIRY/RubyPlus/BPearl | **1248** | 6~12块 | 16~128 | 3B |
| RS EMX | **812** | 1块 | — | — |
| RS EMX Mini | **820** | 1块 | — | — |
| Ouster OS1-128 | **24896** | 16个方位块 | 128 | 12B |
| 禾赛故障消息包 | **99** | — | — | — |

---

## 五、从 UDP 字节到 `PacketData` 的转换逻辑

所有解析函数都遵循同一模式——**把厂商私有字节格式翻译成统一的内部结构**：

```python
# 统一内部格式（内存中，非磁盘格式）
struct PacketData:
    timestamp: double          # 从包内提取的硬件时间戳（秒）
    azimuth_in_degree: double  # 本次扫描的方位角 [0, 360)
    ranges: uint16[]           # 每线束的距离（raw ticks，乘 meters_per_tick → 米）
    intensities: uint8[]       # 每线束的强度（0~255）
```

解析之后 `UpdateCurrentOrNextSpin` 把 `PacketData` 累积进 `Spin` 的 `CalibratedReturn` 数组，完成从"厂商格式字节流"到"统一点云帧"的全链路转换。

这个模块总共输出三类消息，全部通过共享内存（SHM）发出：

---

## 输出一：Spin / PointCloud 帧（主输出）

这是最核心的输出，也是感知模块的数据来源。

**旋转雷达**（禾赛 Pandar 系列、RS 速腾系列）输出 **Spin**：
- 一帧 = 雷达转一圈（约 100ms）采集的所有点
- 每个点是一个 `CalibratedReturn`：`x, y, z, range, intensity`，已从雷达坐标系转到车体坐标系
- 附带 `SpinMetadata`：雷达 ID、型号、是否分段帧（partial）、scan 数量

**固态雷达**（Livox、RS EMX 系列）输出 **PointCloud**：
- 同样是一帧点云，格式略有不同（无 scan 概念，直接是点列表）

两者都分**两阶段发布**：
- **partial（分段帧）**：攒够 128 个 scan 就先发出去，让感知尽早拿到数据
- **full（完整帧）**：整圈结束时再发一次完整帧

---

## 输出二：EncodedLidarFrame（压缩编码帧，可选）

同一份点云数据的 Snappy 压缩版，用于日志录制和传输带宽敏感的场景：

```2494:2497:onboard/lidar/spin_publisher_module.cc
    auto shm_msg =
        ShmMessage::CreateToWrite(lidar_frame_.size(), SHM_ENCODED_LIDAR_FRAME,
                                  "encoded_lidar_frame", "");
```

通过 `FLAGS_enable_spin_publish_encoded_lidar_frame` 开关控制是否发送。

---

## 输出三：LidarFaultMessageProto（雷达健康状态）

来自雷达固件的故障码，每 5 秒发布一次：

```690:691:onboard/lidar/spin_publisher_module.cc
    lite_module_->Publish(lidar_fault_message_proto_,
                          "lidar_fault_message_proto")
```

包含雷达内部的硬件故障码（电机转速异常、温度过高等），供 Monitor/健康管理模块消费。

---

## 一句话总结

```
UDP 裸包  →  [SpinPublisherModule]  →  点云帧（Spin/PointCloud）
                                    →  压缩帧（EncodedLidarFrame，可选）
                                    →  故障状态（LidarFaultMessageProto）
```

感知模块订阅的是**第一类输出**，录包/传输用的是**第二类**，运维监控用的是**第三类**。