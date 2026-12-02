#include "connected_mechanics_sim/worker/contact3d.h"
#include "physics/collision3d/collision_static_mesh_contact_3d.h"
#include <math.h>
#include <string.h>
static BallCollisionVec3 ball(CmsVec3 p){return (BallCollisionVec3){p.x,p.y,p.z};}
static bool point(CmsVec3 p){return cms_c3_finite(p)&&fabs(p.x)<=10&&fabs(p.y)<=10&&fabs(p.z)<=10;}
CmsContact3dStatus cms_contact3d_query(const CmsContact3dSphere *s,const CmsContact3dTriangle *t,CmsContact3dGeometry *out)
{
    if(!s||!t||!out||!point(s->position)||!isfinite(s->radius)||s->radius<.01||s->radius>.5)return CMS_CONTACT3D_INVALID;
    for(unsigned i=0;i<3;i++)if(!point(t->position[i]))return CMS_CONTACT3D_INVALID;
    CmsVec3 ab=cms_c3_sub(t->position[1],t->position[0]),ac=cms_c3_sub(t->position[2],t->position[0]);
    double aa=cms_c3_dot(ab,ab),bb=cms_c3_dot(ac,ac),cross2=cms_c3_dot(cms_c3_cross(ab,ac),cms_c3_cross(ab,ac));
    for(unsigned i=0;i<3;i++){double length=cms_c3_length(cms_c3_sub(t->position[i],t->position[(i+1)%3]));if(length<.01||length>2)return CMS_CONTACT3D_DEGENERATE;}
    if(!isfinite(cross2)||cross2<1e-12*aa*bb)return CMS_CONTACT3D_DEGENERATE;
    CoreMeshAssetRuntimeVertex v[3]={0};for(unsigned i=0;i<3;i++)v[i].position=(CoreObjectVec3){t->position[i].x,t->position[i].y,t->position[i].z};
    CoreMeshAssetRuntimeTriangle tri={.a=0,.b=1,.c=2};
    BallCollisionMeshSource3D source={.asset_id="cms-nominated-triangle",.vertices=v,.vertex_count=3,.triangles=&tri,.triangle_count=1,.connected_component_count=1,.consistently_wound=true};
    source.local_bounds.min_m=source.local_bounds.max_m=ball(t->position[0]);
    for(unsigned i=1;i<3;i++){
#define BOUND(axis) source.local_bounds.min_m.axis=fmin(source.local_bounds.min_m.axis,t->position[i].axis);source.local_bounds.max_m.axis=fmax(source.local_bounds.max_m.axis,t->position[i].axis)
        BOUND(x);BOUND(y);BOUND(z);
#undef BOUND
    }
    BallCollisionStaticMesh3D mesh;ball_collision_static_mesh_3d_init(&mesh);
    if(!ball_collision_static_mesh_3d_build(&source,ball_collision_vec3(0,0,0),ball_collision_quat3d_identity(),false,&mesh))return CMS_CONTACT3D_NATIVE_REFUSED;
    BallGjkShape3D sphere=ball_gjk_shape_3d_sphere(ball(s->position),64);BallCollisionStaticMeshContactPatch3D patch;
    /* An enclosing 64m query sphere covers the admitted +/-10m box. Its
     * radius affects candidate coverage only; physical radius/gap below use
     * caller s->radius. Native margin remains zero (public limit <=1m). */
    bool ok=ball_collision_static_mesh_contact_patch_3d(&sphere,&mesh,0,&patch);ball_collision_static_mesh_3d_free(&mesh);
    if(!ok||patch.contact_count!=1||patch.capacity_drops||patch.triangle_queries!=1)return CMS_CONTACT3D_NATIVE_REFUSED;
    BallCollisionVec3 p=patch.contacts[0].point_m;CmsContact3dGeometry g={0};g.closest=(CmsVec3){p.x,p.y,p.z};
    CmsVec3 delta=cms_c3_sub(g.closest,s->position);g.distance=cms_c3_length(delta);g.gap=g.distance-s->radius;
    if(!(g.distance>1e-12))return CMS_CONTACT3D_AMBIGUOUS_NORMAL;
    g.normal=cms_c3_scale(delta,1/g.distance);
    CmsVec3 ap=cms_c3_sub(g.closest,t->position[0]);double d=cms_c3_dot(ab,ac);
    g.weight[1]=(bb*cms_c3_dot(ab,ap)-d*cms_c3_dot(ac,ap))/cross2;
    g.weight[2]=(aa*cms_c3_dot(ac,ap)-d*cms_c3_dot(ab,ap))/cross2;g.weight[0]=1-g.weight[1]-g.weight[2];
    double sum=0;unsigned active=0;
    for(unsigned i=0;i<3;i++){
        if(!isfinite(g.weight[i])||g.weight[i]<-1e-12||g.weight[i]>1+1e-12)return CMS_CONTACT3D_LIMIT;
        if(fabs(g.weight[i])<=1e-12)g.weight[i]=0;
        sum+=g.weight[i];if(g.weight[i]>0)active++;
    }
    if(!(sum>0))return CMS_CONTACT3D_LIMIT;
    CmsVec3 reconstructed={0};for(unsigned i=0;i<3;i++){g.weight[i]/=sum;reconstructed=cms_c3_add(reconstructed,cms_c3_scale(t->position[i],g.weight[i]));}
    if(cms_c3_length(cms_c3_sub(g.closest,reconstructed))>1e-10)return CMS_CONTACT3D_LIMIT;
    g.feature=active==3?CMS_CONTACT3D_FACE:active==2?CMS_CONTACT3D_EDGE:CMS_CONTACT3D_VERTEX;*out=g;return CMS_CONTACT3D_OK;
}
