#include "connected_mechanics_sim/mechanics/mechanics_edge_response.h"
#include "connected_mechanics_sim/mechanics/mechanics_coulomb_response.h"
#include <math.h>
#include <string.h>

typedef CoreCollision2DVec2 V;
static V add(V a,V b){return core_collision2d_vec2_add(a,b);}
static V sub(V a,V b){return core_collision2d_vec2_sub(a,b);}
static V scale(V a,double b){return core_collision2d_vec2_scale(a,b);}
static double dot(V a,V b){return core_collision2d_vec2_dot(a,b);}
static double cross(V a,V b){return core_collision2d_vec2_cross(a,b);}
static V perp(V a){return core_collision2d_vec2(-a.y,a.x);}
static bool finite_v(V a){return isfinite(a.x)&&isfinite(a.y);}
static bool nonnegative(double x){return isfinite(x)&&x>=0;}

/* J_i^T maps a contact impulse to an endpoint impulse. The opposite endpoint
 * pair supplies the surface-offset moment absent from a centreline proxy. */
static V pullback(V impulse,V edge_perp,V offset,double fraction,double sign,double length2){
    return add(scale(impulse,fraction),scale(edge_perp,sign*cross(offset,impulse)/length2));
}

bool connected_mechanics_sim_edge_contact_response(const ConnectedMechanicsEdgeContactInput *in,
    ConnectedMechanicsEdgeContactResponse *out){
    if(!in||!out||!finite_v(in->point)||!finite_v(in->normal)||!finite_v(in->body_position)||
       !finite_v(in->body_velocity)||!isfinite(in->body_omega)||!nonnegative(in->body_inverse_mass)||
       !nonnegative(in->body_inverse_inertia)||!nonnegative(in->friction)||
       !isfinite(in->t)||in->t<0||in->t>1)return false;
    for(unsigned i=0;i<2;++i)if(!finite_v(in->position[i])||!finite_v(in->velocity[i])||!nonnegative(in->inverse_mass[i]))return false;
    V edge=sub(in->position[1],in->position[0]);double length2=dot(edge,edge);
    double normal2=dot(in->normal,in->normal);
    if(!isfinite(length2)||length2<=1e-20||!isfinite(normal2)||fabs(normal2-1)>1e-10)return false;
    V n=scale(in->normal,1/sqrt(normal2)),tangent=perp(n),edge_perp=perp(edge);
    V centre=add(scale(in->position[0],1-in->t),scale(in->position[1],in->t));
    V offset=sub(in->point,centre),arm=sub(in->point,in->body_position);
    V jac_n[2],jac_t[2];
    jac_n[0]=pullback(n,edge_perp,offset,1-in->t,-1,length2);
    jac_n[1]=pullback(n,edge_perp,offset,in->t,1,length2);
    jac_t[0]=pullback(tangent,edge_perp,offset,1-in->t,-1,length2);
    jac_t[1]=pullback(tangent,edge_perp,offset,in->t,1,length2);
    double bn=cross(arm,n),bt=cross(arm,tangent);
    double vn=dot(in->body_velocity,n)+in->body_omega*bn;
    double vt=dot(in->body_velocity,tangent)+in->body_omega*bt;
    double knn=in->body_inverse_mass+in->body_inverse_inertia*bn*bn;
    double ktt=in->body_inverse_mass+in->body_inverse_inertia*bt*bt;
    double knt=in->body_inverse_inertia*bn*bt;
    for(unsigned i=0;i<2;++i){
        vn-=dot(jac_n[i],in->velocity[i]);vt-=dot(jac_t[i],in->velocity[i]);
        knn+=in->inverse_mass[i]*dot(jac_n[i],jac_n[i]);
        ktt+=in->inverse_mass[i]*dot(jac_t[i],jac_t[i]);
        knt+=in->inverse_mass[i]*dot(jac_n[i],jac_t[i]);
    }
    if(!isfinite(vn)||!isfinite(vt)||!nonnegative(knn)||!nonnegative(ktt)||!isfinite(knt))return false;
    ConnectedMechanicsEdgeContactResponse result;memset(&result,0,sizeof(result));
    if(vn>=0||knn==0){*out=result;return true;}
    ConnectedMechanicsCoulombResponse response;
    if(!connected_mechanics_sim_coulomb_response(knn,ktt,knt,vn,vt,in->friction,&response))return false;
    double jn=response.normal_impulse,jt=response.tangent_impulse;
    result.normal_impulse=jn;result.tangent_impulse=jt;
    result.applied=response.applied;result.sliding=response.sliding;
    V body_impulse=add(scale(n,jn),scale(tangent,jt));
    result.impulse_on_edge=scale(body_impulse,-1);
    result.body_delta_velocity=scale(body_impulse,in->body_inverse_mass);
    result.body_angular_impulse=cross(arm,body_impulse);
    result.body_delta_omega=result.body_angular_impulse*in->body_inverse_inertia;
    for(unsigned i=0;i<2;++i){
        result.endpoint_impulse[i]=add(scale(jac_n[i],-jn),scale(jac_t[i],-jt));
        result.endpoint_delta_velocity[i]=scale(result.endpoint_impulse[i],in->inverse_mass[i]);
        if(!finite_v(result.endpoint_impulse[i])||!finite_v(result.endpoint_delta_velocity[i]))return false;
    }
    if(!finite_v(result.impulse_on_edge)||!finite_v(result.body_delta_velocity)||
       !isfinite(result.body_angular_impulse)||!isfinite(result.body_delta_omega))return false;
    *out=result;return true;
}
