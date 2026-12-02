#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include <math.h>
CmsVec3 cms_c3_add(CmsVec3 a,CmsVec3 b){return (CmsVec3){a.x+b.x,a.y+b.y,a.z+b.z};}
CmsVec3 cms_c3_sub(CmsVec3 a,CmsVec3 b){return (CmsVec3){a.x-b.x,a.y-b.y,a.z-b.z};}
CmsVec3 cms_c3_scale(CmsVec3 a,double s){return (CmsVec3){a.x*s,a.y*s,a.z*s};}
double cms_c3_dot(CmsVec3 a,CmsVec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
CmsVec3 cms_c3_cross(CmsVec3 a,CmsVec3 b){return (CmsVec3){a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
double cms_c3_length(CmsVec3 a){return sqrt(cms_c3_dot(a,a));}
bool cms_c3_finite(CmsVec3 a){return isfinite(a.x)&&isfinite(a.y)&&isfinite(a.z);}
bool cms_c3_membrane(const CmsCloth3dTriangle *t,const CmsVec3 p[3],unsigned family,double *value,CmsVec3 g[3]){
    if(!t||!p||!value||!g||family>2)return false;
    CmsVec3 u={0},v={0};
    for(size_t i=0;i<3;i++){if(!cms_c3_finite(p[i]))return false;u=cms_c3_add(u,cms_c3_scale(p[i],t->du[i]));v=cms_c3_add(v,cms_c3_scale(p[i],t->dv[i]));}
    *value=family==0?.5*(cms_c3_dot(u,u)-1):family==1?.5*(cms_c3_dot(v,v)-1):cms_c3_dot(u,v);
    for(size_t i=0;i<3;i++)g[i]=family==0?cms_c3_scale(u,t->du[i]):family==1?cms_c3_scale(v,t->dv[i]):cms_c3_add(cms_c3_scale(v,t->du[i]),cms_c3_scale(u,t->dv[i]));
    return isfinite(*value)&&cms_c3_finite(g[0])&&cms_c3_finite(g[1])&&cms_c3_finite(g[2]);
}
bool cms_c3_dihedral(const CmsVec3 p[4],double *angle,CmsVec3 g[4]){
    if(!p||!angle||!g)return false;
    for(size_t i=0;i<4;i++)if(!cms_c3_finite(p[i]))return false;
    CmsVec3 e=cms_c3_sub(p[1],p[0]),a=cms_c3_sub(p[2],p[0]),b=cms_c3_sub(p[3],p[0]);
    CmsVec3 n=cms_c3_cross(e,a),m=cms_c3_cross(b,e);double l=cms_c3_length(e),na=cms_c3_length(n),ma=cms_c3_length(m);
    if(!(l>1e-10&&na>1e-12&&ma>1e-12))return false;
    n=cms_c3_scale(n,1/na);m=cms_c3_scale(m,1/ma);
    *angle=atan2(cms_c3_dot(cms_c3_scale(e,1/l),cms_c3_cross(n,m)),cms_c3_dot(n,m));
    g[2]=cms_c3_scale(n,-l/na);g[3]=cms_c3_scale(m,-l/ma);
    double ta=cms_c3_dot(a,e)/(l*l),tb=cms_c3_dot(b,e)/(l*l);
    g[0]=cms_c3_add(cms_c3_scale(g[2],ta-1),cms_c3_scale(g[3],tb-1));
    g[1]=cms_c3_add(cms_c3_scale(g[2],-ta),cms_c3_scale(g[3],-tb));
    return isfinite(*angle)&&cms_c3_finite(g[0])&&cms_c3_finite(g[1]);
}
