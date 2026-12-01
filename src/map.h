#ifndef MAP_H
#define MAP_H

#include "rtmath.h"

typedef struct {
    const wchar_t *name;
    double er;         /* 相对介电常数 */
    double sigma;      /* 电导率 S/m */
    double thickness;  /* 墙体厚度 m */
    unsigned char r, g, b;
} Material;

extern const Material MATERIALS[];
extern const int MATERIAL_COUNT;

enum { MAT_CONCRETE = 0, MAT_BRICK, MAT_GLASS, MAT_DRYWALL, MAT_METAL, MAT_WOOD };

typedef struct {
    V2 a, b;
    int mat;
} Wall;

typedef struct {
    V2 p[4];
    int n;
    int mat;
    int room;   /* 1 = 室内房间(仅描边), 0 = 实心建筑 */
} Building;

typedef enum { MAP_GRID = 0, MAP_RANDOM = 1, MAP_INDOOR = 2 } MapMode;

typedef struct {
    double w, h;
    Wall *wall;
    int nwall, capwall;
    Building *bld;
    int nbld, capbld;
    MapMode mode;
    unsigned seed;
    double density;
} World;

void world_init(World *wd, double w, double h);
void world_free(World *wd);
void world_generate(World *wd, MapMode mode, unsigned seed, double density);

#endif