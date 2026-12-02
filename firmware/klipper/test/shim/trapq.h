// Layout-compatible subset of klippy/chelper/trapq.h (Klipper, GPLv3)
#ifndef TRAPQ_H
#define TRAPQ_H
struct list_node { struct list_node *next, *prev; };
struct coord { union { struct { double x, y, z; }; double axis[3]; }; };
struct move {
    double print_time, move_t;
    double start_v, half_accel;
    struct coord start_pos, axes_r;
    struct list_node node;
};
struct coord move_get_coord(struct move *m, double move_time);
#endif
