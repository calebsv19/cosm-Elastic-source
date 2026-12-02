#include "project_contact_material_format.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <errno.h>
#include <math.h>
static bool write_id(char *out,size_t cap,size_t *used,uint64_t id) {
    if(*used>=cap)return false;
    int n=snprintf(out+*used,cap-*used,",%" PRIu64,id);
    if(n<0 || (size_t)n>=cap-*used)return false;
    *used+=(size_t)n;return true;
}
bool cms_project_contact_material_serialize(const ConnectedMechanicsContactBindings *b,char *out,size_t cap) {
    if(!b || !out || cap==0 || b->version!=1 || !connected_mechanics_sim_contact_bindings_validate(b,
        CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY,CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY,
        CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY))return false;
    int n=snprintf(out,cap,"dynamic.contact_material=1");if(n<0 || (size_t)n>=cap)return false;
    size_t used=(size_t)n;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;++i)if(!write_id(out,cap,&used,b->nodes[i]))return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY;++i)if(!write_id(out,cap,&used,b->static_colliders[i]))return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY;++i)if(!write_id(out,cap,&used,b->kinematic_bodies[i]))return false;
    if(!write_id(out,cap,&used,b->pair_count))return false;
    for(size_t i=0;i<b->pair_count;++i) {
        if(!write_id(out,cap,&used,b->pairs[i].surface_a) || !write_id(out,cap,&used,b->pairs[i].surface_b))return false;
        n=snprintf(out+used,cap-used,",%.17g,%.17g",b->pairs[i].coefficients.friction,b->pairs[i].coefficients.restitution);
        if(n<0 || (size_t)n>=cap-used)return false;
        used+=(size_t)n;
    }
    return true;
}
static char *token(char **cursor) {
    if(!cursor || !*cursor)return NULL;
    char *start=*cursor,*end=strchr(start,',');
    if(end){*end='\0';*cursor=end+1;}else *cursor=NULL;
    return start;
}
static bool read_id(char **cursor,uint64_t *out) {
    char *s=token(cursor),*end=NULL;
    if(!s || *s<'0' || *s>'9')return false;
    errno=0;uintmax_t value=strtoumax(s,&end,10);
    if(errno || !end || *end || value>UINT64_MAX)return false;
    *out=(uint64_t)value;return true;
}
static bool read_double(char **cursor,double *out) {
    char *s=token(cursor),*end=NULL;if(!s || !*s)return false;
    errno=0;double value=strtod(s,&end);
    if((errno && !(errno==ERANGE && isfinite(value) && value!=0)) || !end || end==s || *end)return false;
    *out=value;return true;
}
bool cms_project_contact_material_parse(const char *text,ConnectedMechanicsContactBindings *out) {
    const char prefix[]="dynamic.contact_material=1,";
    if(!text || !out || strncmp(text,prefix,sizeof(prefix)-1)!=0 || strlen(text)>=CMS_CONTACT_MATERIAL_TEXT_CAPACITY)return false;
    char buffer[CMS_CONTACT_MATERIAL_TEXT_CAPACITY];snprintf(buffer,sizeof(buffer),"%s",text+sizeof(prefix)-1);
    char *cursor=buffer;ConnectedMechanicsContactBindings b={0};b.version=1;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;++i)if(!read_id(&cursor,&b.nodes[i]))return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY;++i)if(!read_id(&cursor,&b.static_colliders[i]))return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY;++i)if(!read_id(&cursor,&b.kinematic_bodies[i]))return false;
    uint64_t count;if(!read_id(&cursor,&count) || count>CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY)return false;b.pair_count=(size_t)count;
    for(size_t i=0;i<b.pair_count;++i)
        if(!read_id(&cursor,&b.pairs[i].surface_a) || !read_id(&cursor,&b.pairs[i].surface_b) ||
           !read_double(&cursor,&b.pairs[i].coefficients.friction) || !read_double(&cursor,&b.pairs[i].coefficients.restitution))return false;
    if(cursor || !connected_mechanics_sim_contact_bindings_validate(&b,CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY,
        CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY,CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY))return false;
    *out=b;return true;
}

bool cms_project_surface_ids_serialize(const uint64_t *ids,size_t count,char *out,size_t cap) {
    if(!ids || !count || !out || !cap)return false;
    int n=snprintf(out,cap,"%" PRIu64,ids[0]);if(n<0 || (size_t)n>=cap)return false;
    size_t used=(size_t)n;
    for(size_t i=1;i<count;++i)if(!write_id(out,cap,&used,ids[i]))return false;
    return true;
}
bool cms_project_surface_ids_parse(char *text,uint64_t *ids,size_t count) {
    if(!text || !ids || !count)return false;
    char *cursor=text;
    for(size_t i=0;i<count;++i)if(!read_id(&cursor,&ids[i]))return false;
    return cursor==NULL;
}
