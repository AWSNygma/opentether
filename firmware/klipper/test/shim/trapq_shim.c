// move_get_coord() as in klippy/chelper/trapq.c (Klipper, GPLv3)
#include "trapq.h"
struct coord
move_get_coord(struct move *m, double move_time)
{
    double move_dist = (m->start_v + m->half_accel * move_time) * move_time;
    return (struct coord) {
        .x = m->start_pos.x + m->axes_r.x * move_dist,
        .y = m->start_pos.y + m->axes_r.y * move_dist,
        .z = m->start_pos.z + m->axes_r.z * move_dist };
}
