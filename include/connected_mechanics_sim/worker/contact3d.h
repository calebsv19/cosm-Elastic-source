#ifndef CMS_CONTACT3D_H
#define CMS_CONTACT3D_H
#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#define CMS_CONTACT3D_PROFILE "sphere_triangle_normal_bridge_v1"
typedef struct CmsContact3dSphere { CmsVec3 position,velocity;double mass,radius; } CmsContact3dSphere;
typedef struct CmsContact3dTriangle { CmsVec3 position[3],velocity[3];double mass[3]; } CmsContact3dTriangle;
typedef enum CmsContact3dStatus { CMS_CONTACT3D_OK=0,CMS_CONTACT3D_INVALID,CMS_CONTACT3D_DEGENERATE,
    CMS_CONTACT3D_AMBIGUOUS_NORMAL,CMS_CONTACT3D_NATIVE_REFUSED,CMS_CONTACT3D_LIMIT,CMS_CONTACT3D_INJECTED } CmsContact3dStatus;
typedef enum CmsContact3dFeature { CMS_CONTACT3D_FACE=1,CMS_CONTACT3D_EDGE,CMS_CONTACT3D_VERTEX } CmsContact3dFeature;
typedef struct CmsContact3dGeometry {CmsVec3 closest,normal;double weight[3],distance,gap;CmsContact3dFeature feature;} CmsContact3dGeometry;
typedef struct CmsContact3dResult {
    CmsContact3dGeometry geometry;CmsVec3 impulses[3];double impulse,cms_work,pair_energy_change;
    double momentum_error,angular_error,closing_before,closing_after;bool enabled,applied;
} CmsContact3dResult;
/* Two-sided, zero-skin query. Coordinates <=10m abs, radius .01..0.5m,
 * triangle edges .01..2m and sin-angle >=1e-6. Undefined zero-distance
 * normals refuse. Failed calls preserve output. All input/output storage distinct. */
CmsContact3dStatus cms_contact3d_query(const CmsContact3dSphere *,const CmsContact3dTriangle *,CmsContact3dGeometry *);
/* Instantaneous accepted-boundary exchange, three free nodes, zero friction/
 * restitution/correction. Mass .0001..100kg, speeds <=5m/s; penetration <=.01m.
 * No positions, clocks, source or constitutive parameters advance. Refusal
 * preserves both participants and output. fail_phase 1/2 injects staging refusal. */
CmsContact3dStatus cms_contact3d_exchange(CmsContact3dSphere *,CmsContact3dTriangle *,bool,int,CmsContact3dResult *);
/* Existing native cloth owner adapter. Nominated triangle must have three free
 * vertices with canonical positive masses. Phase3 refuses after CMS staging.
 * No global/shared-edge contact arbitration or world time stepping is implied. */
CmsContact3dStatus cms_contact3d_world_exchange(CmsContact3dSphere *,CmsCloth3dWorld *,uint32_t,bool,int,CmsContact3dResult *);
#endif
