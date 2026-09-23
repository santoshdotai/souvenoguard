/* Compiles the public header as plain C (it must stay C-compatible). */
#include "measurepro_c.h"
int main(void) {
  mp_room_options o = {0, 0.999, 1.0};
  mp_room* r = mp_room_create(&o);
  mp_room_destroy(r);
  return mp_version()[0] == '0' ? 0 : 1;
}
