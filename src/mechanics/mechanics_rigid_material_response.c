#include "connected_mechanics_sim/mechanics/mechanics_rigid_material_response.h"
#include <math.h>
typedef CoreCollision2DVec2 V;
static bool finite_v(V v){return isfinite(v.x)&&isfinite(v.y);}
bool connected_mechanics_sim_rigid_material_response(CoreRigid2DBody *a,CoreRigid2DBody *b,
    V point,V normal,uint64_t surface_a,uint64_t surface_b,const ConnectedMechanicsContactPair *pairs,
    size_t count,ConnectedMechanicsContactCoefficients fallback,ConnectedMechanicsCoulombResponse *response,
    ConnectedMechanicsResolvedContactMaterial *material) {
    if(!a||!b||a==b||!response||!material||!core_rigid2d_body_validate(a)||!core_rigid2d_body_validate(b)||
       !finite_v(point)||!finite_v(normal))return false;
    double n2=core_collision2d_vec2_dot(normal,normal);
    if(!isfinite(n2)||fabs(n2-1)>1e-10)return false;
    ConnectedMechanicsResolvedContactMaterial selected;
    if(!connected_mechanics_sim_contact_material_resolve(1,surface_a,surface_b,pairs,count,fallback,
       CONNECTED_MECHANICS_CONTACT_SCENE_FALLBACK,1,&selected)||selected.coefficients.restitution!=0)return false;
    normal=core_collision2d_vec2_scale(normal,1/sqrt(n2));
    V tangent=core_collision2d_vec2(-normal.y,normal.x);
    V arm_a=core_collision2d_vec2_sub(point,a->position_m),arm_b=core_collision2d_vec2_sub(point,b->position_m);
    double an=core_collision2d_vec2_cross(arm_a,normal),at=core_collision2d_vec2_cross(arm_a,tangent);
    double bn=core_collision2d_vec2_cross(arm_b,normal),bt=core_collision2d_vec2_cross(arm_b,tangent);
    double ia=a->lock_rotation?0:a->inverse_inertia,ib=b->lock_rotation?0:b->inverse_inertia;
    double mass=a->inverse_mass+b->inverse_mass;
    V relative=core_collision2d_vec2_sub(b->velocity_mps,a->velocity_mps);
    double vn=core_collision2d_vec2_dot(relative,normal)+b->angular_velocity_radps*bn-a->angular_velocity_radps*an;
    double vt=core_collision2d_vec2_dot(relative,tangent)+b->angular_velocity_radps*bt-a->angular_velocity_radps*at;
    ConnectedMechanicsCoulombResponse result;
    if(!connected_mechanics_sim_coulomb_response(mass+ia*an*an+ib*bn*bn,mass+ia*at*at+ib*bt*bt,
        ia*an*at+ib*bn*bt,vn,vt,selected.coefficients.friction,&result))return false;
    CoreRigid2DBody ca=*a,cb=*b;
    V impulse=core_collision2d_vec2_add(core_collision2d_vec2_scale(normal,result.normal_impulse),
        core_collision2d_vec2_scale(tangent,result.tangent_impulse));
    ca.velocity_mps=core_collision2d_vec2_sub(ca.velocity_mps,core_collision2d_vec2_scale(impulse,ca.inverse_mass));
    cb.velocity_mps=core_collision2d_vec2_add(cb.velocity_mps,core_collision2d_vec2_scale(impulse,cb.inverse_mass));
    ca.angular_velocity_radps-=ia*core_collision2d_vec2_cross(arm_a,impulse);
    cb.angular_velocity_radps+=ib*core_collision2d_vec2_cross(arm_b,impulse);
    if(!core_rigid2d_body_validate(&ca)||!core_rigid2d_body_validate(&cb))return false;
    *a=ca;*b=cb;*response=result;*material=selected;return true;
}
