#pragma once

#include <vector>
#include <list>
#include "../../lv2/src/parameters.h"
#include "../../lv2/src/mapping.h"

using namespace std;

Mapping loadScenario(int index)
{
    Mapping mapping;
    mapping.initMap();

    std::string env_filename = "./show/env_files/"+to_string(index)+".dat";
    double data[11];

    point visual_T_wi;
    point visual_base_point;

    char map_dist2obj[100][100][100];
    char map_ob[100][100][100];
    char map_obing[100][100][100];

    ifstream infile(env_filename.c_str(), ios::binary);
    infile.read((char*)&data[0], sizeof(data));
    infile.read((char*)&map_dist2obj[0][0][0], sizeof(map_dist2obj));
    infile.read((char*)&map_ob[0][0][0], sizeof(map_ob));
    infile.read((char*)&map_obing[0][0][0], sizeof(map_obing));

    T_wi[0] = data[0];
    T_wi[1] = data[1];
    T_wi[2] = data[2];

    mapping.base_coordinate.x = data[3];
    mapping.base_coordinate.y = data[4];
    mapping.base_coordinate.z = data[5];

    Quaterniond visual_Q_wi(data[9], data[6], data[7], data[8]);
    R_wi = visual_Q_wi.toRotationMatrix();

    for (int X = 0; X < 10; X++){
        for (int Y = 0; Y < 10; Y++){
            for (int Z = 0; Z < 10; Z++){
                sub_map* cur_sub_map = mapping.getSubMap(X, Y, Z);
                cur_sub_map->OCCPUPAED = 1;
                for (int i = 0; i < 10; i++){
                    for (int j = 0; j < 10; j++){
                        for (int k = 0; k < 10; k++){
                            int x = X * 10 + i;
                            int y = Y * 10 + j;
                            int z = Z * 10 + k;
                            
                            cur_sub_map->dist2obj[i][j][k] = map_dist2obj[x][y][z];
                            cur_sub_map->ob[i][j][k] = map_ob[x][y][z];
                            cur_sub_map->obing[i][j][k] = map_obing[x][y][z];
                        }
                    }
                }
            }
        }
    }
    return mapping;
}