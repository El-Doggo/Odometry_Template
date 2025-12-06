#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <iostream>
#include <sstream>
#include <cstring>
#include <fstream>
#include <algorithm>
#include <vector>

#include "v5.h"
#include "v5_vcs.h"

#include "RobotConfig.hpp"
#include "OdomFunc.hpp"

#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)