set here [file dirname [file normalize [info script]]]
cd [file dirname $here]
open_project test_lqr_AI_v22.gprj
set_option -top_module test_lqr_AI_v22
set_option -output_base_name test_lqr_AI_v22
# The design is close to the GW2A routing/CLS limits.  This placement and
# router combination completed successfully after the high-fanout tick was
# split into local registered copies in the top level.
set_option -place_option 1
set_option -route_option 2
set_option -clock_route_order 1
set_option -route_maxfan 100
set_option -timing_driven 1
run all

