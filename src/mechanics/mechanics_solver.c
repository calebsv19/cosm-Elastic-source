#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct ExperimentLookup {
    size_t node_indices[CONNECTED_MECHANICS_NODE_CAPACITY];
    size_t member_indices[CONNECTED_MECHANICS_MEMBER_CAPACITY];
    size_t node_count;
    size_t member_count;
} ExperimentLookup;

static const ConnectedMechanicsMaterial *find_material(const ConnectedMechanicsModel *model, const char *id) {
    size_t index; for (index = 0u; index < model->material_count; ++index) if (strcmp(model->materials[index].id, id) == 0) return &model->materials[index]; return NULL;
}
static const ConnectedMechanicsSection *find_section(const ConnectedMechanicsModel *model, const char *id) {
    size_t index; for (index = 0u; index < model->section_count; ++index) if (strcmp(model->sections[index].id, id) == 0) return &model->sections[index]; return NULL;
}
static int local_node_index(const ConnectedMechanicsModel *model, const ExperimentLookup *lookup, const char *id) {
    size_t index; for (index = 0u; index < lookup->node_count; ++index) if (strcmp(model->nodes[lookup->node_indices[index]].id, id) == 0) return (int)index; return -1;
}
static void set_failure(ConnectedMechanicsExperimentResult *result, ConnectedMechanicsSolveCode code, const char *message) {
    result->code = code; (void)snprintf(result->message, sizeof(result->message), "%s", message);
}
const char *connected_mechanics_sim_solve_code_name(ConnectedMechanicsSolveCode code) {
    switch (code) { case CONNECTED_MECHANICS_SOLVE_OK: return "ok"; case CONNECTED_MECHANICS_SOLVE_INVALID_MODEL: return "invalid_model"; case CONNECTED_MECHANICS_SOLVE_UNDERCONSTRAINED: return "underconstrained"; case CONNECTED_MECHANICS_SOLVE_NUMERIC_FAILURE: return "numeric_failure"; } return "invalid";
}
static bool collect_experiment(const ConnectedMechanicsModel *model, const char *id, ExperimentLookup *lookup) {
    size_t index; memset(lookup, 0, sizeof(*lookup));
    for (index = 0u; index < model->node_count; ++index) if (strcmp(model->nodes[index].experiment_id, id) == 0) lookup->node_indices[lookup->node_count++] = index;
    for (index = 0u; index < model->member_count; ++index) if (strcmp(model->members[index].experiment_id, id) == 0) lookup->member_indices[lookup->member_count++] = index;
    return lookup->node_count > 0u && lookup->member_count > 0u;
}
static bool solve_dense(double *matrix, double *rhs, double *solution, size_t dimension) {
    size_t column; size_t row; size_t pivot; if (dimension == 0u) return false;
    for (column = 0u; column < dimension; ++column) {
        double best = fabs(matrix[column * dimension + column]); pivot = column;
        for (row = column + 1u; row < dimension; ++row) { double candidate = fabs(matrix[row * dimension + column]); if (candidate > best) { best = candidate; pivot = row; } }
        if (best < 1e-12) return false;
        if (pivot != column) for (row = column; row < dimension; ++row) { double swap = matrix[column * dimension + row]; matrix[column * dimension + row] = matrix[pivot * dimension + row]; matrix[pivot * dimension + row] = swap; }
        if (pivot != column) { double swap = rhs[column]; rhs[column] = rhs[pivot]; rhs[pivot] = swap; }
        for (row = column + 1u; row < dimension; ++row) { size_t entry; double factor = matrix[row * dimension + column] / matrix[column * dimension + column]; matrix[row * dimension + column] = 0.0; for (entry = column + 1u; entry < dimension; ++entry) matrix[row * dimension + entry] -= factor * matrix[column * dimension + entry]; rhs[row] -= factor * rhs[column]; }
    }
    for (row = dimension; row-- > 0u;) { size_t back_column; double value = rhs[row]; for (back_column = row + 1u; back_column < dimension; ++back_column) value -= matrix[row * dimension + back_column] * solution[back_column]; solution[row] = value / matrix[row * dimension + row]; }
    return true;
}
static void constrain_dof(double *matrix, double *rhs, size_t n, size_t dof) {
    size_t index; for (index = 0u; index < n; ++index) { matrix[dof * n + index] = 0.0; matrix[index * n + dof] = 0.0; } matrix[dof * n + dof] = 1.0; rhs[dof] = 0.0;
}
static bool frame_properties(const ConnectedMechanicsModel *model, const ConnectedMechanicsMember *member, double *area, double *inertia, double *section_modulus, double *density, double *allowable, double *modulus) {
    const ConnectedMechanicsMaterial *material = find_material(model, member->material_id); const ConnectedMechanicsSection *section = find_section(model, member->section_id);
    if (material == NULL || section == NULL) return false; *area = section->width_m * section->height_m; *inertia = section->width_m * section->height_m * section->height_m * section->height_m / 12.0; *section_modulus = *inertia / (section->height_m * 0.5); *density = material->density_kg_per_m3; *allowable = material->allowable_stress_pa; *modulus = material->youngs_modulus_pa; return true;
}
bool connected_mechanics_sim_solve_experiment(const ConnectedMechanicsModel *model, const char *experiment_id, ConnectedMechanicsExperimentResult *result) {
    ExperimentLookup lookup; size_t n; size_t index; double matrix[CONNECTED_MECHANICS_MAX_DOF * CONNECTED_MECHANICS_MAX_DOF]; double original[CONNECTED_MECHANICS_MAX_DOF * CONNECTED_MECHANICS_MAX_DOF]; double load[CONNECTED_MECHANICS_MAX_DOF]; double original_load[CONNECTED_MECHANICS_MAX_DOF]; double displacement[CONNECTED_MECHANICS_MAX_DOF];
    if (result == NULL) return false; memset(result, 0, sizeof(*result)); if (model == NULL || experiment_id == NULL || !connected_mechanics_sim_model_validate(model) || !collect_experiment(model, experiment_id, &lookup)) { set_failure(result, CONNECTED_MECHANICS_SOLVE_INVALID_MODEL, "experiment model is invalid"); return false; }
    (void)snprintf(result->experiment_id, sizeof(result->experiment_id), "%s", experiment_id); result->node_count = lookup.node_count; result->member_count = lookup.member_count; n = lookup.node_count * 3u; memset(matrix, 0, sizeof(matrix)); memset(load, 0, sizeof(load));
    for (index = 0u; index < lookup.member_count; ++index) {
        const ConnectedMechanicsMember *member = &model->members[lookup.member_indices[index]]; int ia = local_node_index(model, &lookup, member->node_a_id); int ib = local_node_index(model, &lookup, member->node_b_id); const ConnectedMechanicsNode *a; const ConnectedMechanicsNode *b; double area, inertia, modulus, density, allowable, section_modulus, dx, dy, length, c, s, axial, bend, length2, local[6][6], transform[6][6], temp[6][6], global[6][6]; size_t row, column, inner; int dofs[6];
        if (ia < 0 || ib < 0 || !frame_properties(model, member, &area, &inertia, &section_modulus, &density, &allowable, &modulus)) { set_failure(result, CONNECTED_MECHANICS_SOLVE_INVALID_MODEL, "member references are invalid"); return false; }
        a = &model->nodes[lookup.node_indices[(size_t)ia]]; b = &model->nodes[lookup.node_indices[(size_t)ib]]; dx = b->x_m - a->x_m; dy = b->y_m - a->y_m; length = hypot(dx, dy); if (length < 1e-9) { set_failure(result, CONNECTED_MECHANICS_SOLVE_INVALID_MODEL, "member length must be positive"); return false; } c = dx / length; s = dy / length; axial = modulus * area / length; bend = modulus * inertia / (length * length * length); length2 = length * length;
        { double values[6][6] = {{axial,0,0,-axial,0,0},{0,12*bend,6*bend*length,0,-12*bend,6*bend*length},{0,6*bend*length,4*bend*length2,0,-6*bend*length,2*bend*length2},{-axial,0,0,axial,0,0},{0,-12*bend,-6*bend*length,0,12*bend,-6*bend*length},{0,6*bend*length,2*bend*length2,0,-6*bend*length,4*bend*length2}}; memcpy(local, values, sizeof(local)); }
        { double values[6][6] = {{c,s,0,0,0,0},{-s,c,0,0,0,0},{0,0,1,0,0,0},{0,0,0,c,s,0},{0,0,0,-s,c,0},{0,0,0,0,0,1}}; memcpy(transform, values, sizeof(transform)); }
        for (row=0u; row<6u; ++row) for (column=0u; column<6u; ++column) { double sum=0.0; for(inner=0u; inner<6u; ++inner) sum += local[row][inner]*transform[inner][column]; temp[row][column]=sum; }
        for (row=0u; row<6u; ++row) for (column=0u; column<6u; ++column) { double sum=0.0; for(inner=0u; inner<6u; ++inner) sum += transform[inner][row]*temp[inner][column]; global[row][column]=sum; }
        dofs[0]=ia*3; dofs[1]=ia*3+1; dofs[2]=ia*3+2; dofs[3]=ib*3; dofs[4]=ib*3+1; dofs[5]=ib*3+2;
        for(row=0u; row<6u; ++row) for(column=0u; column<6u; ++column) matrix[(size_t)dofs[row]*n+(size_t)dofs[column]] += global[row][column];
    }
    for (index=0u; index<model->load_count; ++index) { const ConnectedMechanicsPointLoad *item=&model->loads[index]; int node; if(strcmp(item->experiment_id,experiment_id)!=0) continue; node=local_node_index(model,&lookup,item->node_id); if(node<0) { set_failure(result,CONNECTED_MECHANICS_SOLVE_INVALID_MODEL,"load node is invalid"); return false; } load[(size_t)node*3u]+=item->force_x_n; load[(size_t)node*3u+1u]+=item->force_y_n; load[(size_t)node*3u+2u]+=item->moment_z_nm; }
    memcpy(original,matrix,sizeof(original)); memcpy(original_load,load,sizeof(original_load));
    for(index=0u; index<model->support_count; ++index) { const ConnectedMechanicsSupport *item=&model->supports[index]; int node; if(strcmp(item->experiment_id,experiment_id)!=0) continue; node=local_node_index(model,&lookup,item->node_id); if(node<0) { set_failure(result,CONNECTED_MECHANICS_SOLVE_INVALID_MODEL,"support node is invalid"); return false; } if(item->kind==CONNECTED_MECHANICS_SUPPORT_FIXED) { constrain_dof(matrix,load,n,(size_t)node*3u); constrain_dof(matrix,load,n,(size_t)node*3u+1u); constrain_dof(matrix,load,n,(size_t)node*3u+2u); } else if(item->kind==CONNECTED_MECHANICS_SUPPORT_PIN) { constrain_dof(matrix,load,n,(size_t)node*3u); constrain_dof(matrix,load,n,(size_t)node*3u+1u); } else constrain_dof(matrix,load,n,(size_t)node*3u+1u); }
    if(!solve_dense(matrix,load,displacement,n)) { set_failure(result,CONNECTED_MECHANICS_SOLVE_UNDERCONSTRAINED,"static stiffness matrix is singular or underconstrained"); return false; }
    for(index=0u; index<lookup.node_count; ++index) { size_t dof=index*3u; size_t column; double rx=-original_load[dof], ry=-original_load[dof+1u], rm=-original_load[dof+2u], magnitude; for(column=0u; column<n; ++column) { rx += original[dof*n+column]*displacement[column]; ry += original[(dof+1u)*n+column]*displacement[column]; rm += original[(dof+2u)*n+column]*displacement[column]; } result->displacement_x_m[index]=displacement[dof]; result->displacement_y_m[index]=displacement[dof+1u]; result->rotation_rad[index]=displacement[dof+2u]; result->reaction_x_n[index]=rx; result->reaction_y_n[index]=ry; result->reaction_moment_nm[index]=rm; magnitude=hypot(displacement[dof],displacement[dof+1u]); if(magnitude>result->maximum_displacement_m) result->maximum_displacement_m=magnitude; }
    for(index=0u; index<lookup.member_count; ++index) { const ConnectedMechanicsMember *member=&model->members[lookup.member_indices[index]]; int ia=local_node_index(model,&lookup,member->node_a_id), ib=local_node_index(model,&lookup,member->node_b_id); const ConnectedMechanicsNode *a=&model->nodes[lookup.node_indices[(size_t)ia]], *b=&model->nodes[lookup.node_indices[(size_t)ib]]; double area,inertia,modulus,density,allowable,section_modulus,dx=b->x_m-a->x_m,dy=b->y_m-a->y_m,length=hypot(dx,dy),c=dx/length,s=dy/length,axial,bend,length2,local[6][6],dlocal[6],force[6]={0},stress; size_t row,column; ConnectedMechanicsMemberResult *member_result=&result->members[index];
        (void)frame_properties(model,member,&area,&inertia,&section_modulus,&density,&allowable,&modulus); axial=modulus*area/length; bend=modulus*inertia/(length*length*length); length2=length*length; { double values[6][6]={{axial,0,0,-axial,0,0},{0,12*bend,6*bend*length,0,-12*bend,6*bend*length},{0,6*bend*length,4*bend*length2,0,-6*bend*length,2*bend*length2},{-axial,0,0,axial,0,0},{0,-12*bend,-6*bend*length,0,12*bend,-6*bend*length},{0,6*bend*length,2*bend*length2,0,-6*bend*length,4*bend*length2}}; memcpy(local,values,sizeof(local)); }
        dlocal[0]=c*displacement[(size_t)ia*3u]+s*displacement[(size_t)ia*3u+1u]; dlocal[1]=-s*displacement[(size_t)ia*3u]+c*displacement[(size_t)ia*3u+1u]; dlocal[2]=displacement[(size_t)ia*3u+2u]; dlocal[3]=c*displacement[(size_t)ib*3u]+s*displacement[(size_t)ib*3u+1u]; dlocal[4]=-s*displacement[(size_t)ib*3u]+c*displacement[(size_t)ib*3u+1u]; dlocal[5]=displacement[(size_t)ib*3u+2u];
        for(row=0u;row<6u;++row) for(column=0u;column<6u;++column) force[row]+=local[row][column]*dlocal[column];
        (void)snprintf(member_result->member_id,sizeof(member_result->member_id),"%s",member->id); member_result->axial_force_a_n=force[0]; member_result->shear_force_a_n=force[1]; member_result->bending_moment_a_nm=force[2]; member_result->axial_force_b_n=force[3]; member_result->shear_force_b_n=force[4]; member_result->bending_moment_b_nm=force[5]; stress=fmax(fabs(force[0])/area,fmax(fabs(force[2])/section_modulus,fabs(force[5])/section_modulus)); member_result->maximum_stress_pa=stress; member_result->utilization=stress/allowable; result->mass_kg+=density*area*length; if(member_result->utilization>result->maximum_utilization) result->maximum_utilization=member_result->utilization;
    }
    result->code=CONNECTED_MECHANICS_SOLVE_OK; (void)snprintf(result->message,sizeof(result->message),"ok"); return true;
}
bool connected_mechanics_sim_solve_comparison(const ConnectedMechanicsModel *model, ConnectedMechanicsComparison *comparison) {
    size_t index; if(comparison==NULL || model==NULL || !connected_mechanics_sim_model_validate(model)) return false; memset(comparison,0,sizeof(*comparison)); for(index=0u;index<model->experiment_count;++index) { if(!connected_mechanics_sim_solve_experiment(model,model->experiments[index].id,&comparison->results[index])) return false; comparison->result_count++; } return true;
}
