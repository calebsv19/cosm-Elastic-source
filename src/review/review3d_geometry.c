#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include <math.h>
CoreViewport3DVec3d cms_review3d_transform(const double p[3]){return (CoreViewport3DVec3d){p[0],-p[2],p[1]};}
static bool project(const double p[3],KitRenderRect area,const CoreViewport3DState *camera,double *x,double *y){double z;return connected_mechanics_sim_viewport_project(camera,cms_review3d_transform(p),(double)area.x+area.width*.5,(double)area.y+area.height*.5,x,y,&z);}
static CoreResult segment(KitRenderFrame *f,const double a[3],const double b[3],KitRenderRect area,const CoreViewport3DState *camera,KitRenderColor color,float width){
 double x,y,u,v;if(!project(a,area,camera,&x,&y)||!project(b,area,camera,&u,&v))return (CoreResult){CORE_ERR_INVALID_ARG,"review 3D projection"};
 KitRenderLineCommand line={{(float)x,(float)y},{(float)u,(float)v},width,color,kit_render_identity_transform()};return kit_render_push_line(f,&line);
}
static CoreResult vector(KitRenderFrame *f,const double p[3],const double v[3],double factor,KitRenderRect area,const CoreViewport3DState *camera,KitRenderColor color){
 double q[3];for(unsigned j=0;j<3;j++)q[j]=p[j]+v[j]*factor;
 CoreResult r=segment(f,p,q,area,camera,color,2);double x,y,u,vv;if(r.code!=CORE_OK||!project(p,area,camera,&x,&y)||!project(q,area,camera,&u,&vv))return r;
 double dx=u-x,dy=vv-y,n=hypot(dx,dy);if(n<2)return r;dx/=n;dy/=n;
 for(int sign=-1;sign<=1;sign+=2){KitRenderLineCommand line={{(float)u,(float)vv},{(float)(u-6*dx+sign*3*dy),(float)(vv-6*dy-sign*3*dx)},1.5f,color,kit_render_identity_transform()};r=kit_render_push_line(f,&line);if(r.code!=CORE_OK)break;}return r;
}
CoreResult cms_review3d_geometry_triangle(KitRenderFrame *f,const CmsReview3dSample *s,KitRenderRect area,const CoreViewport3DState *camera,KitRenderColor color,const unsigned ids[3]){
 CoreResult r=kit_render_push_set_clip(f,area);if(r.code!=CORE_OK)return r;
 for(unsigned row=0;row<4;row++)for(unsigned col=0;col<4;col++){
  unsigned a=row*5+col;unsigned tri[2][3]={{a,a+6,a+1},{a,a+5,a+6}};
  for(unsigned t=0;t<2;t++)for(unsigned j=0;j<3;j++){r=segment(f,s->positions[tri[t][j]],s->positions[tri[t][(j+1)%3]],area,camera,color,1.25f);if(r.code!=CORE_OK)goto done;}
 }
 KitRenderColor orange={222,125,32,255},green={25,146,101,255},purple={148,78,189,255};
 for(unsigned i=0;i<3;i++){r=segment(f,s->positions[ids[i]],s->positions[ids[(i+1)%3]],area,camera,orange,3);if(r.code!=CORE_OK)goto done;}
 for(unsigned i=0;i<5;i++){double x,y;if(project(s->positions[i],area,camera,&x,&y)){KitRenderRectCommand mark={{(float)x-4,(float)y-4,8,8},2,orange,kit_render_identity_transform()};r=kit_render_push_rect(f,&mark);if(r.code!=CORE_OK)goto done;}}
 /* Three great circles give a metric sphere, all at the saved radius. */
 for(unsigned plane=0;plane<3;plane++)for(unsigned k=0;k<48;k++){
  double a[3],b[3],theta=(double)k*6.283185307179586/48,next=(double)(k+1)*6.283185307179586/48;
  for(unsigned j=0;j<3;j++){a[j]=s->sphere[j];b[j]=s->sphere[j];}
  unsigned x=(plane+1)%3,y=(plane+2)%3;a[x]+=s->radius*cos(theta);a[y]+=s->radius*sin(theta);b[x]+=s->radius*cos(next);b[y]+=s->radius*sin(next);
  r=segment(f,a,b,area,camera,color,1.6f);if(r.code!=CORE_OK)goto done;
 }
 r=vector(f,s->sphere,s->sphere_velocity,.5,area,camera,green);if(r.code!=CORE_OK)goto done;
 for(unsigned i=0;i<3;i++){r=vector(f,s->positions[ids[i]],s->velocities[ids[i]],.5,area,camera,green);if(r.code!=CORE_OK)goto done;if(s->recorded){r=vector(f,s->positions[ids[i]],s->impulses[i],3,area,camera,orange);if(r.code!=CORE_OK)goto done;}}
 if(s->geometry){r=vector(f,s->closest,s->normal,.1,area,camera,purple);if(r.code!=CORE_OK)goto done;double x,y;if(project(s->closest,area,camera,&x,&y)){KitRenderRectCommand mark={{(float)x-3,(float)y-3,6,6},3,purple,kit_render_identity_transform()};r=kit_render_push_rect(f,&mark);}}
 {double origin[3]={-.5,.32,0};KitRenderColor axes[3]={{201,61,61,255},{25,146,101,255},{86,83,199,255}};for(unsigned j=0;j<3;j++){double v[3]={0};v[j]=1;r=vector(f,origin,v,.15,area,camera,axes[j]);if(r.code!=CORE_OK)goto done;}}
done:if(r.code==CORE_OK)r=kit_render_push_clear_clip(f);return r;
}

CoreResult cms_review3d_geometry(KitRenderFrame *f,const CmsReview3dSample *s,KitRenderRect a,const CoreViewport3DState *c,KitRenderColor color){const unsigned ids[3]={6,12,7};return cms_review3d_geometry_triangle(f,s,a,c,color,ids);}
