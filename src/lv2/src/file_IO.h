#pragma once

#include <iostream>
#include <fstream>
#include <vector>

# include "parameters.h"

using namespace std;

class fileIO
{
public: 
    vector<vector<point>> data;
    string filename;

    void writeVectorsSequential();
    void readVectorsSequential();

    void addVectors(vector<vector<point>> added_vectors);

    fileIO(int times = 0)
    {
        string index_str = to_string(times);
        filename = "./show/path_files/" + index_str + ".dat";
    }
};