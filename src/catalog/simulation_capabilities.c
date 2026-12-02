/* Capability meaning is independent of historical catalog display tags. */
#include "catalog/simulation_capabilities.h"
#include "catalog/simulation_catalog.h"
#include <string.h>
#include <stdbool.h>
cJSON* ball_simulation_capability_matrix(void){
    cJSON* matrix=cJSON_CreateArray();
    for(size_t i=0;i<simulation_catalog_count();++i){
        const SimulationPresetDescriptor* preset=simulation_catalog_at(i);
        const char* p=preset->launch_target;
        bool family=!strcmp(p,"multi_sphere_gravity_box_z_up_v2")||!strcmp(p,"box_box_dynamic_bounded_z_up_v2");
        bool pilot=!strcmp(p,"seeded_compound_gravity_room_z_up_v2");
        bool recorded=!strncmp(p,"collision_scenario_",19)||!strcmp(p,"complex_compound_c2_c4_response_z_up_v2");
        bool known_live=family||pilot||!strcmp(p,"balanced-room")||preset->launch_target_kind==SIMULATION_LAUNCH_TARGET_RANDOM_SCENE||
            !strcmp(p,"box_static_wedge_bounded_z_up_v2")||!strcmp(p,"convex_pair_bounded_z_up_v2")||!strcmp(p,"multi_box_oriented_bounded_z_up_v2")||!strncmp(p,"stl_",4);
        cJSON* row=cJSON_CreateObject();
        cJSON_AddStringToObject(row,"catalog_id",preset->id);
        cJSON_AddStringToObject(row,"profile",p);
        cJSON_AddStringToObject(row,"runtime_mode",recorded?"recorded_playback":known_live?"live_simulation":"unqualified");
        cJSON_AddStringToObject(row,"control_contract",family?"bbf7_native_family_owner":pilot?"bbf5_native_session_owner":"legacy_app_controls");
        cJSON_AddBoolToObject(row,"diagnostic_role",!strncmp(preset->id,"diagnostic.",11));
        cJSON_AddBoolToObject(row,"guarded_ui_mcp_owner",family||pilot);
        cJSON_AddBoolToObject(row,"bounded_jobs",family||pilot);
        cJSON_AddBoolToObject(row,"copied_native_pose",family||pilot);
        cJSON_AddBoolToObject(row,"exact_retained_tick_pose",family);
        cJSON_AddBoolToObject(row,"authored_editing",pilot);
        cJSON_AddBoolToObject(row,"checkpoint_resume",pilot);
        cJSON_AddBoolToObject(row,"arbitrary_scene",false);
        cJSON_AddBoolToObject(row,"scene_renderer_bridge",false);
        cJSON_AddNumberToObject(row,"maximum_retained_ticks",family?2400:0);
        cJSON_AddStringToObject(row,"limit_note",family?"exact committed ticks 0..2400; steps 1..32; preset body count fixed":pilot?"pilot-specific budgets; zero here means no BBF7 retained tick cache":"outside BBF7 migration; legacy route limits and controls apply");
        cJSON_AddItemToArray(matrix,row);
    }
    return matrix;
}
