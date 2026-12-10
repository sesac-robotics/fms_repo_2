#include <mutex>
#include <cmath>
#include <cassert>
#include "sdk_push.hpp"
int main(){
 assert(tracked_id(1)); assert(!tracked_id(~0ULL));
 assert(valid_geometry(1,2,3,4,100,100,.9));
 assert(!valid_geometry(-1,2,3,4,100,100,.9));
 assert(!valid_geometry(1,2,0,4,100,100,.9));
 assert(!valid_geometry(99,2,3,4,100,100,.9));
 assert(!valid_geometry(1,2,3,4,0,100,.9));
 assert(!valid_geometry(NAN,2,3,4,100,100,.9));
 assert(!valid_geometry(1,2,3,4,100,100,NAN));
}
