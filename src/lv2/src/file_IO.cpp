# include "file_IO.h"

using namespace std;

void fileIO::writeVectorsSequential() {
    std::ofstream outFile(filename.c_str(), std::ios::binary);
    if (!outFile) {
        std::cerr << "Error opening file for writing: " << filename << std::endl;
        return;
    }

    std::vector<std::vector<point>> vectors = data;
    
    // 1. 首先写入vector的数量
    const size_t numVectors = vectors.size();
    outFile.write(reinterpret_cast<const char*>(&numVectors), sizeof(size_t));
    
    // 2. 依次写入每个vector
    for (const auto& vec : vectors) {
        // 写入当前vector的大小
        const size_t size = vec.size();
        outFile.write(reinterpret_cast<const char*>(&size), sizeof(size_t));
        
        // 写入当前vector的数据
        outFile.write(reinterpret_cast<const char*>(vec.data()), size * sizeof(point));
    }
    
    outFile.close();
    std::cout << "Successfully wrote " << numVectors << " vectors to " << filename << std::endl;
}

void fileIO::readVectorsSequential() {
    std::ifstream inFile(filename.c_str(), std::ios::binary);
    if (!inFile) {
        std::cerr << "Error opening file: " << filename << std::endl;
        return;
    }
    
    // 1. 读取vector的数量
    size_t numVectors = 0;
    inFile.read(reinterpret_cast<char*>(&numVectors), sizeof(size_t));
    
    std::vector<std::vector<point>> result;
    result.reserve(numVectors);
    
    // 2. 依次读取每个vector
    for (size_t i = 0; i < numVectors; ++i) {
        // 读取当前vector的大小
        size_t size = 0;
        inFile.read(reinterpret_cast<char*>(&size), sizeof(size_t));
        
        // 读取point数据
        std::vector<point> vec(size);
        inFile.read(reinterpret_cast<char*>(vec.data()), size * sizeof(point));
        
        result.push_back(std::move(vec));
    }
    
    inFile.close();
    data = result;
}

void fileIO::addVectors(vector<vector<point>> added_vectors) {
    data.insert(data.end(), added_vectors.begin(), added_vectors.end());
}