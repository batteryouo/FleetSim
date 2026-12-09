#include <fleetsim.h>

int main(void) {
  char* text = NULL;
  const fsim_status status = fsim_config_merge("{}", "{\"physics_dt\":0.01}", &text);
  fsim_string_free(text);
  return status == FSIM_OK && fsim_api_version() == FSIM_API_VERSION && fsim_protocol_version() == 5 ? 0 : 1;
}
