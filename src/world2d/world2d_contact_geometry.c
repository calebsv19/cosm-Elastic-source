#include "world2d_contact_geometry.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
static CmsW2Vec add(CmsW2Vec a,CmsW2Vec b){return (CmsW2Vec){a.x+b.x,a.y+b.y};}
static CmsW2Vec sub(CmsW2Vec a,CmsW2Vec b){return (CmsW2Vec){a.x-b.x,a.y-b.y};}
static CmsW2Vec mul(CmsW2Vec a,double b){return (CmsW2Vec){a.x*b,a.y*b};}
static double dot(CmsW2Vec a,CmsW2Vec b){return a.x*b.x+a.y*b.y;}
static double cross(CmsW2Vec a,CmsW2Vec b){return a.x*b.y-a.y*b.x;}
static double clamp(double a){return fmax(0,fmin(1,a));}
static bool finite_vec(CmsW2Vec a){return isfinite(a.x)&&isfinite(a.y);}
static bool segment_valid(CmsW2Segment a){return finite_vec(a.a)&&finite_vec(a.b)&&isfinite(a.radius)&&a.radius>=0&&isfinite(dot(sub(a.b,a.a),sub(a.b,a.a)))&&dot(sub(a.b,a.a),sub(a.b,a.a))>1e-24;}
static CmsW2Vec at(CmsW2Segment a,double s){return add(a.a,mul(sub(a.b,a.a),s));}
static CmsW2Vec rotate(CmsW2Vec a,double angle){double c=cos(angle),s=sin(angle);return (CmsW2Vec){c*a.x-s*a.y,s*a.x+c*a.y};}
static double point_weight(CmsW2Segment a,CmsW2Vec p){CmsW2Vec d=sub(a.b,a.a);return clamp(dot(sub(p,a.a),d)/dot(d,d));}
static void consider(CmsW2Segment a,CmsW2Segment b,double sa,double sb,double *best,CmsW2Gap *g)
{
    CmsW2Vec pa=at(a,sa),pb=at(b,sb),d=sub(pb,pa);double n=dot(d,d);
    if(n<*best){*best=n;g->a=pa;g->b=pb;g->weight_a=sa;g->weight_b=sb;}
}
bool cms_w2_segment_segment(CmsW2Segment a,CmsW2Segment b,CmsW2Gap *out)
{
    if(out==NULL||!segment_valid(a)||!segment_valid(b))return false;
    CmsW2Gap g={0};double best=DBL_MAX;
    consider(a,b,0,point_weight(b,a.a),&best,&g);consider(a,b,1,point_weight(b,a.b),&best,&g);
    consider(a,b,point_weight(a,b.a),0,&best,&g);consider(a,b,point_weight(a,b.b),1,&best,&g);
    CmsW2Vec da=sub(a.b,a.a),db=sub(b.b,b.a),ab=sub(b.a,a.a);double det=cross(da,db);
    if(fabs(det)>1e-14*hypot(da.x,da.y)*hypot(db.x,db.y)) {
        double s=cross(ab,db)/det,u=cross(ab,da)/det;
        if(s>=0&&s<=1&&u>=0&&u<=1)consider(a,b,s,u,&best,&g);
    }
    if(best==DBL_MAX)return false;
    double distance=sqrt(best);CmsW2Vec d=sub(g.b,g.a);
    if(distance>1e-12)g.normal=mul(d,1/distance);
    else {
        /* Crossed/identical centerlines have no unique normal. Discovery must
         * reject this geometry rather than invent a contact direction. */
        return false;
    }
    g.gap=distance-a.radius-b.radius;
    if (!isfinite(g.gap) || !finite_vec(g.normal))
      return false;
    *out = g;
    return true;
}
bool cms_w2_segment_disc(CmsW2Segment a,CmsW2Vec center,double radius,CmsW2Gap *out)
{
    if(out==NULL||!segment_valid(a)||!finite_vec(center)||!isfinite(radius)||radius<=0)return false;
    CmsW2Gap g={0};g.weight_a=point_weight(a,center);g.a=at(a,g.weight_a);g.b=center;
    CmsW2Vec d=sub(center,g.a);double len=hypot(d.x,d.y);if(len<=1e-12)return false;
    g.normal=mul(d,1/len);g.gap=len-a.radius-radius;if(!isfinite(g.gap))return false;*out=g;return true;
}
bool cms_w2_segment_box(CmsW2Segment a,CmsW2Vec center,double angle,double hw,double hh,CmsW2Gap *out)
{
    if(out==NULL||!segment_valid(a)||!finite_vec(center)||!isfinite(angle)||!isfinite(hw)||!isfinite(hh)||hw<=0||hh<=0)return false;
    CmsW2Segment local={rotate(sub(a.a,center),-angle),rotate(sub(a.b,center),-angle),a.radius};
    /* Embedded centerlines and crossing boundaries require a containment/motion
     * policy in the coordinator. This primitive reports no invented exit face. */
    if((fabs(local.a.x)<=hw&&fabs(local.a.y)<=hh)||(fabs(local.b.x)<=hw&&fabs(local.b.y)<=hh))return false;
    CmsW2Vec vertices[4]={{-hw,-hh},{hw,-hh},{hw,hh},{-hw,hh}};CmsW2Gap best={0};double distance=DBL_MAX;
    for(size_t i=0;i<4;i++) {
        CmsW2Gap q;CmsW2Segment edge={vertices[i],vertices[(i+1)%4],0};
        if(!cms_w2_segment_segment(local,edge,&q))return false;
        if(q.gap<distance){distance=q.gap;best=q;}
    }
    best.a=add(center,rotate(best.a,angle));best.b=add(center,rotate(best.b,angle));best.normal=rotate(best.normal,angle);
    *out=best;return true;
}
bool cms_w2_segment_jacobian(CmsW2Segment a,double weight,CmsW2Vec response,CmsW2Vec direction,double out[4])
{
    if(out==NULL||!segment_valid(a)||!isfinite(weight)||weight<0||weight>1||!finite_vec(response)||!finite_vec(direction))return false;
    CmsW2Vec d=sub(a.b,a.a),offset=sub(response,at(a,weight));double l2=dot(d,d),moment=cross(offset,direction);
    double gx=-d.y/l2,gy=d.x/l2;
    double q[4]={(1-weight)*direction.x-moment*gx,(1-weight)*direction.y-moment*gy,weight*direction.x+moment*gx,weight*direction.y+moment*gy};
    for(size_t i=0;i<4;i++)if(!isfinite(q[i]))return false;
    for (size_t i = 0; i < 4; i++)
      out[i] = q[i];
    return true;
}

/* Source7 straight-line queries keep projection, distance and normal in one
 * calculation. Interior normals come from the line, not a rounded witness.
 * Long-double intermediates use host precision; correctness does not require
 * them to be wider than binary64. Outputs remain binary64.
 * Radial endpoint geometry and all admission thresholds retain their meaning. */
static bool precise_point(CmsW2Segment a,CmsW2Vec center,double radius,CmsW2Gap *g,long double *distance)
{
    long double dx=(long double)a.b.x-a.a.x,dy=(long double)a.b.y-a.a.y;
    long double qx=(long double)center.x-a.a.x,qy=(long double)center.y-a.a.y;
    long double length2=dx*dx+dy*dy,t=(dx*qx+dy*qy)/length2;
    t=fmaxl(0,fminl(1,t));long double nx,ny,d;
    if(t>0&&t<1){
        long double length=sqrtl(length2),signed_distance=(dx*qy-dy*qx)/length;
        d=fabsl(signed_distance);long double sign=signed_distance>0?1:-1;
        nx=-sign*dy/length;ny=sign*dx/length;
    }else{
        nx=qx-t*dx;ny=qy-t*dy;d=hypotl(nx,ny);nx/=d;ny/=d;
    }
    if(!isfinite(d)||d<=1e-12L)return false;
    *g=(CmsW2Gap){.a={(double)((long double)a.a.x+t*dx),(double)((long double)a.a.y+t*dy)},.b=center,
        .normal={(double)nx,(double)ny},.gap=(double)(d-(long double)a.radius-radius),.weight_a=(double)t};
    *distance=d;return isfinite(g->gap)&&finite_vec(g->normal);
}
bool cms_w2_segment_disc_line(CmsW2Segment a,CmsW2Vec center,double radius,CmsW2Gap *out)
{
    if(out==NULL||!segment_valid(a)||!finite_vec(center)||!isfinite(radius)||radius<=0)return false;
    CmsW2Gap g;long double distance;if(!precise_point(a,center,radius,&g,&distance))return false;
    *out=g;return true;
}
static bool line_queries(CmsW2Segment a,CmsW2Segment b,CmsW2Gap *out,CmsW2Gap *endpoints)
{
    /* Keep the original crossed/degenerate geometry rejection contract. */
    CmsW2Gap original;if(out==NULL||!cms_w2_segment_segment(a,b,&original))return false;
    CmsW2Gap best={0};long double distance=LDBL_MAX;
    for(unsigned endpoint=0;endpoint<2;endpoint++){
        CmsW2Gap q;long double d;
        if(!precise_point(a,endpoint?b.b:b.a,b.radius,&q,&d))return false;
        q.weight_b=(double)endpoint;if(endpoints)endpoints[endpoint]=q;if(d<distance){distance=d;best=q;}
    }
    for(unsigned endpoint=0;endpoint<2;endpoint++){
        CmsW2Gap q;long double d;
        if(!precise_point(b,endpoint?a.b:a.a,a.radius,&q,&d))return false;
        CmsW2Vec point=q.a;q.a=q.b;q.b=point;q.normal.x=-q.normal.x;q.normal.y=-q.normal.y;
        q.weight_b=q.weight_a;q.weight_a=(double)endpoint;if(endpoints)endpoints[2+endpoint]=q;if(d<distance){distance=d;best=q;}
    }
    *out=best;return true;
}

bool cms_w2_segment_segment_line(CmsW2Segment a,CmsW2Segment b,CmsW2Gap *out)
{return line_queries(a,b,out,0);}
bool cms_w2_segment_segment_line_manifold(CmsW2Segment a,CmsW2Segment b,CmsW2Gap *out,CmsW2Gap endpoints[4])
{return endpoints!=0&&line_queries(a,b,out,endpoints);}
