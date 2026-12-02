#include "connected_mechanics_sim/worker/contact3d.h"
#include "physics/rigid3d/rigid_contact_point_solver_3d.h"
#include <math.h>
static BallCollisionVec3 vec(CmsVec3 p){return (BallCollisionVec3){p.x,p.y,p.z};}
CmsContact3dStatus cms_contact3d_exchange(CmsContact3dSphere *owner,CmsContact3dTriangle *cloth,bool enabled,int fail,CmsContact3dResult *out)
{
    if(!owner||!cloth||!out||fail<0||fail>2)return CMS_CONTACT3D_INVALID;
    CmsContact3dSphere s=*owner;CmsContact3dTriangle t=*cloth;CmsContact3dResult r={.enabled=enabled};
    if(!isfinite(s.mass)||s.mass<.0001||s.mass>100||!cms_c3_finite(s.velocity)||cms_c3_length(s.velocity)>5)return CMS_CONTACT3D_INVALID;
    for(unsigned i=0;i<3;i++)if(!isfinite(t.mass[i])||t.mass[i]<.0001||t.mass[i]>100||!cms_c3_finite(t.velocity[i])||cms_c3_length(t.velocity[i])>5)return CMS_CONTACT3D_INVALID;
    CmsContact3dStatus status=cms_contact3d_query(&s,&t,&r.geometry);if(status)return status;
    if(!enabled||r.geometry.gap>0){if(fail)return CMS_CONTACT3D_INJECTED;*out=r;return CMS_CONTACT3D_OK;}
    if(r.geometry.gap<-.01)return CMS_CONTACT3D_LIMIT;
    CmsVec3 witness_velocity={0};double inverse=0;
    for(unsigned i=0;i<3;i++){double w=r.geometry.weight[i];inverse+=w*w/t.mass[i];witness_velocity=cms_c3_add(witness_velocity,cms_c3_scale(t.velocity[i],w));}
    BallRigidBody3D body,proxy;
    if(!ball_rigid_body_init_dynamic_3d(&body,1,ball_collision_shape_3d_sphere(s.radius),vec(s.position),vec(s.velocity),s.mass,ball_rigid_body_material_3d(0,0))||
       !ball_rigid_body_init_dynamic_3d(&proxy,2,ball_collision_shape_3d_sphere(.01),vec(r.geometry.closest),vec(witness_velocity),1/inverse,ball_rigid_body_material_3d(0,0)))return CMS_CONTACT3D_NATIVE_REFUSED;
    BallRigid3DDynamicPairContact contact={.point_m=vec(r.geometry.closest),.normal_from_a_to_b=vec(r.geometry.normal),.penetration_depth_m=-r.geometry.gap,.restitution=0,.position_correction_fraction=0};
    BallRigid3DDynamicPairContactResult response;
    if(!ball_rigid3d_solve_dynamic_pair_contact_point(&body,&proxy,&contact,&response))return CMS_CONTACT3D_NATIVE_REFUSED;
    if(fail==1)return CMS_CONTACT3D_INJECTED;
    r.impulse=response.normal_impulse_kg_mps;r.applied=response.response_applied;r.closing_before=response.normal_speed_before_mps;r.closing_after=response.normal_speed_after_mps;
    CmsVec3 old=s.velocity;s.velocity=(CmsVec3){body.velocity_mps.x,body.velocity_mps.y,body.velocity_mps.z};
    CmsVec3 ball_impulse=cms_c3_scale(cms_c3_sub(s.velocity,old),s.mass),momentum=ball_impulse,angular=cms_c3_cross(s.position,ball_impulse);
    for(unsigned i=0;i<3;i++){
        r.impulses[i]=cms_c3_scale(r.geometry.normal,r.geometry.weight[i]*r.impulse);
        CmsVec3 dv=cms_c3_scale(r.impulses[i],1/t.mass[i]);
        r.cms_work+=cms_c3_dot(r.impulses[i],cms_c3_add(t.velocity[i],cms_c3_scale(dv,.5)));
        t.velocity[i]=cms_c3_add(t.velocity[i],dv);
        if(!cms_c3_finite(t.velocity[i])||cms_c3_length(t.velocity[i])>5)return CMS_CONTACT3D_LIMIT;
        momentum=cms_c3_add(momentum,r.impulses[i]);angular=cms_c3_add(angular,cms_c3_cross(t.position[i],r.impulses[i]));
    }
    r.pair_energy_change=r.cms_work+.5*s.mass*cms_c3_dot(cms_c3_sub(s.velocity,old),cms_c3_add(s.velocity,old));
    r.momentum_error=cms_c3_length(momentum);r.angular_error=cms_c3_length(angular);
    if(!isfinite(r.pair_energy_change)||r.pair_energy_change>1e-12||r.momentum_error>1e-12||r.angular_error>1e-12||
       cms_c3_length(s.velocity)>5||cms_c3_length((CmsVec3){body.angular_velocity_radps.x,body.angular_velocity_radps.y,body.angular_velocity_radps.z})>1e-12)return CMS_CONTACT3D_LIMIT;
    if(fail==2)return CMS_CONTACT3D_INJECTED;
    *owner=s;*cloth=t;*out=r;return CMS_CONTACT3D_OK;
}
