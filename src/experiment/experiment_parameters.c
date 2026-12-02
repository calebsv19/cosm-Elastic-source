#include "connected_mechanics_sim/experiment/experiment.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include <math.h>
#include <string.h>
/* Source point mass is authoritative. Total includes held points; nominal
 * density uses the undeformed rectangular grid area, including curtains. */
size_t cms_experiment_fields(const ConnectedMechanicsProjectDocument *d,CmsPhysicalField *out) {
    if(!d || !out)return 0;
    if(d->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D && d->cloth3d_source_present) {
        const CmsCloth3dSource *s=&d->cloth3d_source;
        CmsPhysicalField f[]={{"gravity_y","m/s2",s->gravity_m_s2.y,-100,100},{"areal_density","kg/m2",s->density_kg_m2,.01,10},{"warp_stiffness","N/m",s->warp_n_m,1,5000},{"weft_stiffness","N/m",s->weft_n_m,1,5000},{"shear_stiffness","N/m",s->shear_n_m,1,5000},{"bending_rigidity","N m",s->bend_nm,1e-7,.01},{"external_drag","1/s",s->drag_per_s,0,20},{"normal_load","Pa",s->load_pa.z,-1,1},{"initial_wave","m",s->wave_m,0,.02},{"grid","5/9",s->grid,5,9},{"substeps","count",s->substeps,1,32},{"iterations","count",s->iterations,1,32},{"span","m",s->span_m,.1,1},{"anchors","0=free 1=corners 2=row",s->anchors,0,2},{"orientation","0=vertical 1=horizontal",s->orientation,0,1},{"top_y","m",s->top_y_m,-.5,5}};
        memcpy(out,f,sizeof(f));return 16;
    }
    if(d->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH && d->scalable_cloth_source_present) {
        ConnectedMechanicsScalableClothSource s=d->scalable_cloth_source;
        if(!connected_mechanics_sim_scalable_cloth_make_material_explicit(&s))return 0;
        double count=(double)s.rows*s.columns,area=(s.rows-1.)*(s.columns-1.)*s.spacing_m*s.spacing_m;
        CmsPhysicalField fields[]={
          {"gravity_y","m/s2",s.gravity_y_m_per_s2,-100,100},
          {"point_mass","kg",s.point_mass_kg,1e-6,10},
          {"total_authored_mass","kg",s.point_mass_kg*count,1e-6*count,10*count},
          {"nominal_area_density","kg/m2",s.point_mass_kg*count/area,1e-6*count/area,10*count/area},
          {"stretch_compliance","m/N",s.material.stretch_compliance_m_per_n,0,1},
          {"shear_compliance","m/N",s.material.shear_compliance_m_per_n,0,1},
          {"distance_bend_compliance","m/N",s.material.bend_compliance_m_per_n,0,1},
          {"velocity_retention_per_480","fraction",s.material.velocity_retention_per_480,0,1},
          {"correction_damping","fraction",s.material.correction_damping,0,1},
          {"rest_kind","1=flat 2=curtain",s.rest.kind,1,2},
          {"curtain_span_ratio","fraction",s.rest.curtain_span_ratio,.7,1},
          {"iterations","5/10/20",s.solve_profile.projection_iterations_per_substep,5,20}};
        memcpy(out,fields,sizeof(fields));return 12;
    }
    if(d->mixed_scene_present || d->rigid_present)return 0;
    const ConnectedMechanicsDynamicAssembly *a=&d->dynamic_assembly;
    if(a->node_count==2 && a->connector_count==1 && a->constraint_count==0) {
        CmsPhysicalField f[]={{"gravity_y","m/s2",a->gravity_y_m_per_s2,-100,100},{"load_mass","kg",a->nodes[1].mass_kg,.01,10},{"rest_length","m",a->connectors[0].rest_length_m,.1,2},{"stiffness","N/m",a->connectors[0].stiffness_n_per_m,5,100},{"spring_damping","N s/m",a->connectors[0].damping_n_s_per_m,0,10}};
        memcpy(out,f,sizeof(f));return 5;
    }
    if(a->node_count==2 && !a->connector_count && a->constraint_count==1 && a->constraints[0].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION) {
        CmsPhysicalField f[]={{"gravity_y","m/s2",a->gravity_y_m_per_s2,-100,100},{"load_mass","kg",a->nodes[1].mass_kg,.01,10},{"rest_length","m",a->constraints[0].rest_length_m,.1,2},{"tension_compliance","m/N",a->constraints[0].compliance_m_per_n,0,1},{"external_drag","N s/m",a->linear_damping_n_s_per_m,0,10}};
        memcpy(out,f,sizeof(f));return 5;
    }
    return 0;
}
bool cms_experiment_set(ConnectedMechanicsProjectDocument *d,size_t field,double value) {
    CmsPhysicalField f[CMS_EXPERIMENT_FIELDS];size_t n=cms_experiment_fields(d,f);
    if(field>=n || !isfinite(value) || value<f[field].minimum || value>f[field].maximum)return false;
    ConnectedMechanicsProjectDocument candidate=*d;
    if(candidate.active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D) {
        CmsCloth3dSource *s=&candidate.cloth3d_source;
        switch(field) {
            case 0:s->gravity_m_s2.y=value;break;case 1:s->density_kg_m2=value;break;case 2:s->warp_n_m=value;break;case 3:s->weft_n_m=value;break;case 4:s->shear_n_m=value;break;case 5:s->bend_nm=value;break;case 6:s->drag_per_s=value;break;case 7:s->load_pa.z=value;break;case 8:s->wave_m=value;break;
            case 9:if(value!=5 && value!=9)return false;s->grid=(uint32_t)value;break;
            case 10:case 11:if(value!=floor(value))return false;if(field==10)s->substeps=(uint32_t)value;else s->iterations=(uint32_t)value;break;
            case 12:s->span_m=value;break;case 13:if(value!=floor(value))return false;s->anchors=(uint32_t)value;break;case 14:if(value!=floor(value))return false;s->orientation=(uint32_t)value;break;case 15:s->top_y_m=value;break;default:return false;
        }
        if(!cms_c3_source_valid(s))return false;
    } else if(candidate.active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH) {
        ConnectedMechanicsScalableClothSource *s=&candidate.scalable_cloth_source;
        if(!connected_mechanics_sim_scalable_cloth_make_material_explicit(s))return false;
        switch(field) {
         case 0:s->gravity_y_m_per_s2=value;break;
         case 1:s->point_mass_kg=value;break;
         case 2:s->point_mass_kg=value/((double)s->rows*s->columns);break;
         case 3:s->point_mass_kg=value*(s->rows-1.)*(s->columns-1.)*s->spacing_m*s->spacing_m/((double)s->rows*s->columns);break;
         case 4:s->material.stretch_compliance_m_per_n=value;break;
         case 5:s->material.shear_compliance_m_per_n=value;break;
         case 6:s->material.bend_compliance_m_per_n=value;break;
         case 7:s->material.velocity_retention_per_480=value;break;
         case 8:s->material.correction_damping=value;break;
         case 9:if(value!=1 && value!=2)return false;s->rest.kind=(ConnectedMechanicsRestKind)(unsigned)value;break;
         case 10:s->rest.curtain_span_ratio=value;break;
         case 11:if(value!=5 && value!=10 && value!=20)return false;s->solve_profile.projection_iterations_per_substep=(uint32_t)value;break;
         default:return false;
        }
        if(field==9 || field==10) {
            if(s->anchor_count!=2 || s->anchors[0].row || s->anchors[1].row || s->anchors[0].column || s->anchors[1].column!=s->columns-1)return false;
            double mid=(s->anchors[0].target_x_m+s->anchors[1].target_x_m)*.5;
            double span=(s->columns-1.)*s->spacing_m*(s->rest.kind==CONNECTED_MECHANICS_REST_RELAXED_CURTAIN?s->rest.curtain_span_ratio:1);
            s->anchors[0].target_x_m=mid-span*.5;s->anchors[1].target_x_m=mid+span*.5;
        }
        if(!connected_mechanics_sim_scalable_cloth_source_validate(s))return false;
    } else {
        ConnectedMechanicsDynamicAssembly *a=&candidate.dynamic_assembly;
        bool spring=a->connector_count==1;
        switch(field) {
         case 0:a->gravity_y_m_per_s2=value;break;
         case 1:a->nodes[1].mass_kg=value;break;
         case 2:if(spring)a->connectors[0].rest_length_m=value;else a->constraints[0].rest_length_m=value;break;
         case 3:if(spring)a->connectors[0].stiffness_n_per_m=value;else a->constraints[0].compliance_m_per_n=value;break;
         case 4:if(spring)a->connectors[0].damping_n_s_per_m=value;else a->linear_damping_n_s_per_m=value;break;
         default:return false;
        }
        if(!connected_mechanics_sim_dynamic_assembly_validate(a))return false;
    }
    *d=candidate;return true;
}
bool cms_experiment_example(size_t index,ConnectedMechanicsProjectDocument *d) {
    if(!d || index>4)return false;
    ConnectedMechanicsProjectDocument c=*d;
    c.mixed_scene_present=c.rigid_present=c.scalable_cloth_source_present=c.cloth3d_source_present=false;
    memset(&c.cloth3d_source,0,sizeof(c.cloth3d_source));c.schema_minor=24u;
    c.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL;
    memset(&c.mixed_scene,0,sizeof(c.mixed_scene));memset(&c.rigid_world,0,sizeof(c.rigid_world));
    if(index>=3) {
        cms_c3_source_default(&c.cloth3d_source,(unsigned)(index-3));
        c.cloth3d_source_present=true;c.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D;c.schema_minor=25u;
    } else if(index==1) {
        ConnectedMechanicsScalableClothSource *s=&c.scalable_cloth_source;
        if(!connected_mechanics_sim_scalable_cloth_preset_at(1,s) || !connected_mechanics_sim_scalable_cloth_make_material_explicit(s))return false;
        s->rows=s->columns=5;s->spacing_m=.075;s->top_y_m=.3;s->point_mass_kg=.09/25.;
        s->anchors[0]=(ConnectedMechanicsScalableClothAnchor){0,0,-.15,.3};s->anchors[1]=(ConnectedMechanicsScalableClothAnchor){0,4,.15,.3};
        strcpy(s->scene_id,"p4_hanging_cloth_v1");strcpy(s->label,"Hanging Cloth Experiment");
        c.scalable_cloth_source_present=true;c.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
        if(!connected_mechanics_sim_scalable_cloth_source_validate(s))return false;
    } else {
        ConnectedMechanicsDynamicAssembly *a=&c.dynamic_assembly;
        if(index==0) {
            if(!connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(a))return false;
            a->connectors[0].damping_n_s_per_m=8;
            a->nodes[1].authored_y_m=a->nodes[0].authored_y_m-a->connectors[0].rest_length_m;
        } else {
            if(!connected_mechanics_sim_seed_tension_rope(a))return false;
            a->node_count=2;a->constraint_count=1;a->connector_count=0;
            a->nodes[0].authored_x_m=0;a->nodes[0].authored_y_m=0;
            a->nodes[1].authored_x_m=.5;a->nodes[1].authored_y_m=0;
            a->constraints[0].rest_length_m=1;a->constraints[0].compliance_m_per_n=0;a->linear_damping_n_s_per_m=0;
        }
        if(!connected_mechanics_sim_dynamic_assembly_validate(a))return false;
    }
    /* Normalize only the newly constructed example through the existing source
     * grammar: shortened labels and trimmed arrays must survive exact readback. */
    char text[65536];size_t bytes=0;ConnectedMechanicsProjectDocument normalized;
    if(connected_mechanics_sim_project_serialize(&c,text,sizeof(text),&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK || connected_mechanics_sim_project_parse(text,bytes,&normalized).code!=CONNECTED_MECHANICS_PROJECT_OK)return false;
    *d=normalized;return true;
}
