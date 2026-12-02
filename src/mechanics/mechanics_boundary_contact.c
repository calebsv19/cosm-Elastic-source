#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include <math.h>
#include <float.h>

typedef CoreCollision2DVec2 V;
static V add(V a,V b){return core_collision2d_vec2_add(a,b);}
static V sub(V a,V b){return core_collision2d_vec2_sub(a,b);}
static V mul(V a,double s){return core_collision2d_vec2_scale(a,s);}
static double dot(V a,V b){return core_collision2d_vec2_dot(a,b);}
static double closest(V a,V b,V p) {
    V d=sub(b,a);double l=dot(d,d);
    return l<1e-20?0:fmax(0,fmin(1,dot(sub(p,a),d)/l));
}
/* Exact capsule/OBB separating axes: box faces, segment normal, and box
 * vertex/segment closest-feature axes. Degenerate segments are circles. */
bool connected_mechanics_sim_boundary_contact(V a,V b,double radius,
 const CoreRigid2DBody *body,double *weight,CoreCollision2DManifold *m) {
    if(!body || !weight || !m || !isfinite(radius) || radius<=0)return false;
    *m=core_collision2d_manifold_zero();
    V center=core_collision2d_transform_point(body->shape.offset,body->position_m,body->angle_rad);
    double t=closest(a,b,center);V point=add(a,mul(sub(b,a),t));*weight=t;
    if(body->shape.kind==CORE_COLLISION2D_SHAPE_CIRCLE) {
        if(dot(sub(point,center),sub(point,center))<1e-20 && dot(sub(b,a),sub(b,a))>1e-20) {
            V d=sub(b,a),n;core_collision2d_vec2_normalize(core_collision2d_vec2(-d.y,d.x),&n);
            if(dot(body->velocity_mps,n)>0)n=mul(n,-1);
            V cp=add(point,mul(n,radius));
            return core_collision2d_manifold_init(m,1001,body->id,CORE_COLLISION2D_SHAPE_CIRCLE,body->shape.kind,n,radius+body->shape.data.circle.radius,&cp,1);
        }
        int hit=core_collision2d_contact_circle_circle(1001,body->id,point,radius,center,body->shape.data.circle.radius,m);
        return hit>=0;
    }
    if(body->shape.kind!=CORE_COLLISION2D_SHAPE_BOX)return false;
    V u=core_collision2d_rotate(core_collision2d_vec2(1,0),body->angle_rad);
    V v=core_collision2d_vec2(-u.y,u.x),d=sub(b,a),axes[7];
    axes[0]=u;axes[1]=v;axes[2]=core_collision2d_vec2(-d.y,d.x);
    double hw=body->shape.data.box.half_width,hh=body->shape.data.box.half_height;
    for(size_t i=0;i<4;++i) {
        V corner=add(center,add(mul(u,(i&1)?hw:-hw),mul(v,(i&2)?hh:-hh)));
        axes[i+3]=sub(corner,add(a,mul(d,closest(a,b,corner))));
    }
    double depth=DBL_MAX;V normal=u;
    for(size_t i=0;i<7;++i) {
        V n; if(!core_collision2d_vec2_normalize(axes[i],&n))continue;
        double x=dot(a,n),y=dot(b,n),lo=fmin(x,y)-radius,hi=fmax(x,y)+radius;
        double extent=hw*fabs(dot(u,n))+hh*fabs(dot(v,n)),c=dot(center,n);
        double positive=hi-(c-extent),negative=(c+extent)-lo;
        if(positive<0 || negative<0)return true;
        if(fmin(positive,negative)<depth) {depth=fmin(positive,negative);normal=positive<=negative?n:mul(n,-1);}
    }
    /* Choose the middle of the overlapping tangent intervals for a face hit;
     * otherwise choose the segment's support endpoint. This avoids spurious
     * torque at a box corner when a horizontal edge covers a whole face. */
    V tangent=core_collision2d_vec2(-normal.y,normal.x);
    double da=dot(a,normal),db=dot(b,normal);
    if(fabs(da-db)>1e-9)t=da>db?0:1;
    else {
        double x=dot(a,tangent),y=dot(b,tangent),c=dot(center,tangent);
        double extent=hw*fabs(dot(u,tangent))+hh*fabs(dot(v,tangent));
        double target=.5*(fmax(fmin(x,y),c-extent)+fmin(fmax(x,y),c+extent));
        t=fabs(y-x)<1e-15?0:fmax(0,fmin(1,(target-x)/(y-x)));
    }
    point=add(add(a,mul(d,t)),mul(normal,radius));*weight=t;
    return core_collision2d_manifold_init(m,1001,body->id,CORE_COLLISION2D_SHAPE_CIRCLE,
        body->shape.kind,normal,depth,&point,1);
}
