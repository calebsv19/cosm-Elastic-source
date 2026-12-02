/* Small, source-authored material experiments. No alternative solver. */
#include "live3d_internal.h"
#include <string.h>
CmsLive3dParams cms_live3d_example_params(size_t i){
 CmsLive3dParams p={.speed=.02,.stiffness=1,.cloth_only=true,.material_explicit=true,.material={50,20,.00005,1}};
 if(i<25){p.material_demo=(unsigned)((i-17)/2+1);bool firm=i%2==0;
  if(p.material_demo==1)p.material.stretch_n_m=firm?200:12.5;
  if(p.material_demo==2)p.material.shear_n_m=firm?80:5;
  if(p.material_demo==3){p.material.stretch_n_m=200;p.material.shear_n_m=80;p.material.bending_nm=firm?.0002:.0000125;}
  if(p.material_demo==4)p.material.damping_per_s=firm?2:0;
 }else {p=cms_live3d_params(15);cms_live3d_materialize(&p);if(i==26)p.material.shear_n_m=40;if(i==27)p.material.stretch_n_m=40;if(i==28)p.material.damping_per_s=0;}
 return p;
}
void cms_live3d_example_source(CmsLive3dParams p,CmsCloth3dSource *s){
 if(!p.material_demo)return;
 s->grid=5;s->orientation=p.material_demo==3?1:0;s->anchors=2;s->span_m=.3;s->wave_m=0;s->gravity_m_s2=(CmsVec3){0};s->load_pa=(CmsVec3){0};s->initial_velocity_m_s=(CmsVec3){0};
 if(p.material_demo==1)s->load_pa.y=-.5;
 if(p.material_demo==2)s->load_pa.x=.5;
 if(p.material_demo==3)s->load_pa.y=-.001;
 if(p.material_demo==4)s->initial_velocity_m_s.z=.05;
}
const char *cms_live3d_demo_purpose(unsigned demo){
 static const char *const text[]={"","Tension: compare tip extension and stretch strain","Shear: compare sideways tip travel and shear strain","Bending: gentle cantilever load; compare tip deflection","Damping: initial motion, no load; compare decay and loss"};
 return demo<=4?text[demo]:"";
}
const char *cms_live3d_stability(CmsLive3dParams p){
 CmsLive3dMaterial m=cms_live3d_material(p);
 if(p.material_demo){for(size_t i=17;i<25;i++){CmsLive3dParams q=cms_live3d_example_params(i);CmsLive3dMaterial n=q.material;if(p.material_demo==q.material_demo&&m.stretch_n_m==n.stretch_n_m&&m.shear_n_m==n.shear_n_m&&m.bending_nm==n.bending_nm&&m.damping_per_s==n.damping_per_s)return "Material lab: checked 10s; exploration continues";}return "Material lab variation: no matched duration proof";}
 if(p.supported&&p.contact&&p.speed==.02&&p.gravity_mps2==9.81&&p.drop_height_m==.01&&p.tangent_mps==0&&p.contact_substeps==64&&m.stretch_n_m==50&&m.shear_n_m==20&&m.bending_nm==.00005&&m.damping_per_s==1){
  const double positions[][2]={{0,0},{.04,0},{-.04,0},{0,.04},{0,-.04},{.06,.06},{-.06,-.06}};
  for(unsigned i=0;i<7;i++)if(p.placement_x_m==positions[i][0]&&p.placement_z_m==positions[i][1])return "Matched support: checked 10s at this placement";
 }
 if(p.supported&&p.contact&&p.speed==.02&&p.gravity_mps2==9.81&&p.drop_height_m==.01&&p.placement_x_m==.04&&p.placement_z_m==0&&p.tangent_mps==0&&p.contact_substeps==64){
  if(m.shear_n_m==20&&m.bending_nm==.00005&&((m.stretch_n_m==40&&m.damping_per_s==1)||(m.stretch_n_m==50&&m.damping_per_s==0)))return "Limit example: 60deg contact guard near 0.5s";
  if((m.stretch_n_m==50&&m.shear_n_m==20&&m.bending_nm==.00005&&(m.damping_per_s==1||m.damping_per_s==2))||(m.damping_per_s==1&&((m.stretch_n_m==62.5&&m.shear_n_m==20&&m.bending_nm==.00005)||(m.stretch_n_m==50&&((m.shear_n_m==10||m.shear_n_m==40)&&m.bending_nm==.00005))||(m.stretch_n_m==50&&m.shear_n_m==20&&(m.bending_nm==.0000125||m.bending_nm==.0002)))))return "Matched support: checked 10s; not a run limit";
 }
 return p.contact?"Exploring: valid inputs do not guarantee stability":"Contact OFF: flight comparison, no support";
}

bool cms_live3d_example_boundary(CmsCloth3dWorld *w,bool clamped){
 if(!w||w->source.grid!=5||w->source.anchors!=2)return false;
 for(unsigned i=0;i<25;i++){bool fixed=i<(clamped?10u:5u);if(fixed&&(cms_c3_length(cms_c3_sub(w->position[i],w->rest[i]))>1e-12||cms_c3_length(w->velocity[i])>1e-12))return false;w->inverse_mass[i]=fixed?0:1/w->mass_kg[i];}
 return cms_c3_measure(w)&&cms_c3_world_valid(w);
}
