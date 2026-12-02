#ifndef CMS_REVIEW3D_TYPES_H
#define CMS_REVIEW3D_TYPES_H
#include <stdbool.h>
#include <stdint.h>
#include "core_viewport3d.h"
#define CMS_REVIEW3D_RUNS 8u
#define CMS_REVIEW3D_SAMPLES 13u
typedef struct CmsReview3dSample {
 double sphere[3],sphere_velocity[3],radius,positions[25][3],velocities[25][3];
 double energy,external_work,ledger,impulse,window_work,impulses[3][3];
 double closest[3],normal[3],weights[3],gap;bool recorded,geometry,applied;unsigned feature;
} CmsReview3dSample;
#endif
