#include "gv_env.h"

namespace gv {

std::string sub_with_gv_envpath_or(std::string local_path) {
  char * p;
  char * opu = (char *)(local_path.c_str());
  char * file_name= strrchr(opu, '/');

  if(file_name && (p=secure_getenv("GV_CFG_PATH"))) {
    std::string res = p;
    res += file_name;

    printf("GV_CFG_PATH =%s\n",res.c_str()); 
    return res;
  } else {
    printf("GV_CFG_PATH =%s\n",local_path.c_str());
    return local_path;
  }
}

}