#ifndef CMS_CLOTH3D_H
#define CMS_CLOTH3D_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define CMS_C3_POINTS 81u
#define CMS_C3_TRIANGLES 128u
#define CMS_C3_HINGES 176u
#define CMS_C3_PROFILE "surface3d_green_dihedral_xpbd_v1"
typedef struct CmsVec3 { double x,y,z; } CmsVec3;
typedef struct CmsCloth3dSource {
    uint32_t version, grid, orientation, anchors, substeps, iterations, work_limit;
    double span_m, top_y_m, density_kg_m2;
    double warp_n_m, weft_n_m, shear_n_m, bend_nm, drag_per_s;
    CmsVec3 gravity_m_s2, load_pa, initial_velocity_m_s;
    double wave_m;
    bool plane_enabled;
    double plane_y_m, skin_m;
} CmsCloth3dSource;
typedef struct CmsCloth3dTriangle {
    uint32_t v[3]; double du[3],dv[3],area_m2;
} CmsCloth3dTriangle;
typedef struct CmsCloth3dHinge { uint32_t v[4]; double rest_rad,weight; } CmsCloth3dHinge;
typedef struct CmsCloth3dDiagnostics {
    double kinetic_j,elastic_j,gravity_j,total_j;
    double warp_strain,weft_strain,shear_strain,bend_rad,minimum_area_m2;
    double maximum_depth_m,anchor_error_m,penetration_m,normal_variation,anchor_reaction_n;
    double damping_loss_j,external_work_j,integration_defect_j;
    double projection_position_work_j,projection_velocity_work_j;
    double contact_position_work_j,contact_velocity_loss_j,contact_impulse_ns;
    double ledger_residual_j;
    uint32_t contacts,work,worst_triangle,worst_hinge;
} CmsCloth3dDiagnostics;
typedef struct CmsCloth3dWorld {
    CmsCloth3dSource source;
    uint32_t point_count,triangle_count,hinge_count;
    CmsVec3 rest[CMS_C3_POINTS],position[CMS_C3_POINTS],velocity[CMS_C3_POINTS],normal[CMS_C3_POINTS],anchor_force_n[CMS_C3_POINTS];
    double mass_kg[CMS_C3_POINTS],inverse_mass[CMS_C3_POINTS];
    CmsCloth3dTriangle triangles[CMS_C3_TRIANGLES];
    CmsCloth3dHinge hinges[CMS_C3_HINGES];
    double membrane_lambda[CMS_C3_TRIANGLES][3],bend_lambda[CMS_C3_HINGES],contact_lambda[CMS_C3_POINTS];
    uint64_t steps; double time_s; bool compiled;
    CmsCloth3dDiagnostics diagnostics;
} CmsCloth3dWorld;
CmsVec3 cms_c3_add(CmsVec3 a,CmsVec3 b);
CmsVec3 cms_c3_sub(CmsVec3 a,CmsVec3 b);
CmsVec3 cms_c3_scale(CmsVec3 a,double s);
double cms_c3_dot(CmsVec3 a,CmsVec3 b);
CmsVec3 cms_c3_cross(CmsVec3 a,CmsVec3 b);
double cms_c3_length(CmsVec3 a);
bool cms_c3_finite(CmsVec3 a);
bool cms_c3_membrane(const CmsCloth3dTriangle *t,const CmsVec3 p[3],unsigned family,double *value,CmsVec3 gradient[3]);
bool cms_c3_dihedral(const CmsVec3 p[4],double *angle,CmsVec3 gradient[4]);
void cms_c3_source_default(CmsCloth3dSource *s,unsigned preset);
bool cms_c3_source_valid(const CmsCloth3dSource *s);
bool cms_c3_compile(const CmsCloth3dSource *s,CmsCloth3dWorld *out);
bool cms_c3_measure(CmsCloth3dWorld *w);
bool cms_c3_world_valid(const CmsCloth3dWorld *w);
/* Atomic external impulse to three distinct free vertices of one nominated
 * triangle. SI N s; exact nodal kinetic work enters external_work_j. No pose,
 * clock, material or multiplier change. False preserves owner and work_out. */
bool cms_c3_triangle_external_impulse(CmsCloth3dWorld *,uint32_t,const CmsVec3[3],double *);
bool cms_c3_step(CmsCloth3dWorld *w,double dt_s);
bool cms_c3_tick(CmsCloth3dWorld *w,double outer_dt_s);
bool cms_c3_source_write(const CmsCloth3dSource *s,char *out,size_t capacity,size_t *size);
bool cms_c3_source_parse(const char *text,CmsCloth3dSource *s);
/* Pointer-free, versioned model checkpoint: topology regenerates from source;
 * position/velocity/multipliers/diagnostics/clock serialize explicitly. */
bool cms_c3_checkpoint_write(const CmsCloth3dWorld *w,unsigned char *out,size_t capacity,size_t *size);
bool cms_c3_checkpoint_read(const unsigned char *data,size_t size,CmsCloth3dWorld *w);
const char *cms_c3_qualified_case(const CmsCloth3dSource *);
uint64_t cms_c3_horizon(const CmsCloth3dSource *);
uint64_t cms_c3_export_horizon(const CmsCloth3dSource *);
#endif
