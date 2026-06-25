#include <iostream>
void memoryLeakExample(int argc, char* argv[]) {
    int* ptr = new int[10]; // Allocate memory for an array of 10 integers
    // Memory leak occurs here because we never delete the allocated memory
    if(argc > 1) {
        std::cout << argv[0] << std::endl;
        return ; // Early return without deleting the allocated memory
    }
    delete[] ptr; // Properly delete the allocated memory
}

int main(int argc, char* argv[]) {
    memoryLeakExample(argc, argv);
    std::cout << argc << std::endl;
    // Memory leak occurs here because we never delete the allocated memory
    return 0;
}