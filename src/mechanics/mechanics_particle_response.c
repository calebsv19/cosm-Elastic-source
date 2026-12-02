#include "connected_mechanics_sim/mechanics/mechanics_particle_response.h"
#include <string.h>
#include <math.h>
bool connected_mechanics_sim_particle_response(uint32_t policy,CoreRigid2DBody *a,
    CoreRigid2DBody *b,const CoreCollision2DManifold *manifold,
    CoreRigid2DSolverConfig config,double dt,CoreRigid2DSolverResult *result) {
    if(policy==0)return core_rigid2d_solver_apply_contact(a,b,manifold,config,result);
    if(policy!=1 || !a || !b || !result || !isfinite(dt) || dt<0)return false;
    CoreRigid2DBody left=*a,right=*b;
    left.lock_rotation=true;right.lock_rotation=true;
    left.inverse_inertia=0;right.inverse_inertia=0;
    CoreRigid2DFrictionSolverResult solved;
    if(!core_rigid2d_solver_apply_contact_friction(&left,&right,manifold,config,0,&solved))return false;
    /* Integration already advanced the particle using its unconstrained velocity.
     * Apply the tangential impulse to that displacement as well. This makes the
     * discrete position update use the final friction-limited tangent velocity. */
    CoreCollision2DVec2 displacement=core_collision2d_vec2_scale(solved.tangent,solved.tangent_impulse_kg_mps*dt);
    left.position_m=core_collision2d_vec2_sub(left.position_m,core_collision2d_vec2_scale(displacement,left.inverse_mass));
    right.position_m=core_collision2d_vec2_add(right.position_m,core_collision2d_vec2_scale(displacement,right.inverse_mass));
    if(!core_rigid2d_body_validate(&left) || !core_rigid2d_body_validate(&right))return false;
    memset(result,0,sizeof(*result));
    result->impulse_applied=solved.normal.impulse_applied;
    result->positional_correction_applied=solved.normal.positional_correction_applied;
    result->friction_applied=solved.friction_applied;
    result->normal_speed_before_mps=solved.normal.normal_speed_before_mps;
    result->normal_impulse_kg_mps=solved.normal.normal_impulse_kg_mps;
    result->correction_depth_m=solved.normal.correction_depth_m;
    result->position_correction_a_m=solved.normal.position_correction_a_m;
    result->position_correction_b_m=solved.normal.position_correction_b_m;
    *a=left;*b=right;return true;
}

bool connected_mechanics_sim_particle_response_material(
    uint32_t policy,uint64_t surface_a,uint64_t surface_b,
    const ConnectedMechanicsContactPair *pairs,size_t pair_count,
    ConnectedMechanicsContactMaterialSource fallback_source,
    CoreRigid2DBody *a,CoreRigid2DBody *b,const CoreCollision2DManifold *manifold,
    CoreRigid2DSolverConfig config,double dt,CoreRigid2DSolverResult *result,
    ConnectedMechanicsResolvedContactMaterial *resolved) {
    if(!a || !b || a==b || !manifold || !result || !resolved || policy>1 ||
       !isfinite(dt) || dt<0)return false;
    ConnectedMechanicsResolvedContactMaterial material;
    ConnectedMechanicsContactCoefficients fallback={config.friction_coefficient,config.restitution};
    if(!connected_mechanics_sim_contact_material_resolve(1,surface_a,surface_b,pairs,pair_count,
        fallback,fallback_source,policy,&material))return false;
    if(!config.enable_friction)material.coefficients.friction=0;
    config.friction_coefficient=material.coefficients.friction;
    config.restitution=material.coefficients.restitution;
    CoreRigid2DBody left=*a,right=*b;
    CoreRigid2DSolverResult response;
    if(!connected_mechanics_sim_particle_response(policy,&left,&right,manifold,config,dt,&response))return false;
    *a=left;*b=right;*result=response;*resolved=material;
    return true;
}
