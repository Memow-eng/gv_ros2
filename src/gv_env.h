#ifndef GV_ENV_H
#define GV_ENV_H

#include <string>
#include <stdlib.h>
#include <string.h>
namespace gv {
  std::string sub_with_gv_envpath_or(std::string local_path);
}

#endif // GV_ENV_H