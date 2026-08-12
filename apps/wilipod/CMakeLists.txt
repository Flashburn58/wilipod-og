# WiliPod: flood-mesh chat over one on-board CC1101 (bsp/main_cpu/mesh/,
# bsp/main_cpu/radio/cc1101.c), with a node list / conversation / send UI on
# the display CPU wired to it over mesh_link.h. See mesh/mesh.h for what this
# can and cannot do relative to Meshtastic -- short version: multi-hop
# message delivery, yes; LoRa-class range, no. The underlying flood-mesh
# routing library (bsp/main_cpu/mesh/) keeps its generic "mesh" name on
# purpose -- it's a reusable BSP primitive, not specific to this one app --
# so "mesh_" is still the right prefix for ITS types/functions even though
# the app built on top of it is now named WiliPod, not "mesh".
#
# An earlier build also carried voice messages (record, ADPCM-compress,
# chunk over the mesh, play back on selection) -- removed after real-hardware
# testing never got RF delivery reliable enough; chat's flood routing +
# ack/retry works well, so it stayed.
add_executable(wilipod_display display/main.c)
target_link_libraries(wilipod_display fwog_display_bsp)
# mesh_link.h lives in this directory, shared by both CPU halves.
target_include_directories(wilipod_display PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
fwog_display_app(wilipod_display
    VERSION 016
    DESCRIPTION "WiliPod: convo screen compose moved back to BLUE (was GREEN)")

add_executable(wilipod_main main/main.c)
target_link_libraries(wilipod_main fwog_main_bsp pico_rand pico_unique_id)
target_include_directories(wilipod_main PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
fwog_embed_display_image(wilipod_main)
fwog_main_app(wilipod_main
    VERSION 026
    DESCRIPTION "WiliPod: reverted the 9.6kBaud radio retune -- broke node connectivity on real hardware")
