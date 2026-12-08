#include <vector>
#include "../../lv2/src/parameters.h"
#include "../../lv2/src/mapping.h"
#include "../../lv2/src/file_IO.h"

class PRM {
public:
    PRM(int numSamples, double maxStepSize, point p_0, point p_d);
    std::vector<point> findPath(point start, point goal);

    Mapping mapping;
    void write();

private:
    int numSamples;
    double maxStepSize;
    point p_0, p_d;
    std::vector<point> samples;
    std::vector<std::vector<int>> Graph;

    void generateSamples();
    bool collisionTest(point p1, point p2, double);
    std::vector<point> connectPoints(point p1, point p2);
    
};