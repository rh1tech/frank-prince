/*
 * frank-prince — SDLPoP's fixes and enhancements for the F12 menu: the
 * engine's name (fixes_options_type), a label, a help text; the texts are
 * its menu.c's. The order is the ini's bits too: new ones go at the end.
 *
 * SDLPoP: Copyright (C) 2013-2025 Dávid Nagy
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#define PRINCE_FIXES(X) \
    X(enable_crouch_after_climbing, "Enable crouching after climbing", \
      "Adds a way to crouch immediately after climbing up: press down and forward simultaneously. In the original game, this could not be done (pressing down always causes the kid to climb down).") \
    X(enable_freeze_time_during_end_music, "Freeze time during level end music", \
      "Time runs out while the level ending music plays; however, the music can be skipped by disabling sound. This option stops time while the ending music is playing (so there is no need to disable sound).") \
    X(enable_remember_guard_hp, "Remember guard hitpoints", \
      "Enable guard hitpoints not resetting to their default (maximum) value when re-entering the room.") \
    X(enable_super_high_jump, "Enable super high jump", \
      "Prince in feather mode (after drinking a green potion) can jump 2 stories high.") \
    X(enable_jump_grab, "Enable jump grab", \
      "Prince can grab tiles on the floor above while jumping. Hold Shift and up arrow, but not the forward arrow key.") \
    X(fix_gate_sounds, "Gate sounds", \
      "If a room is linked to itself on the left, the closing sounds of the gates in that room can't be heard.") \
    X(fix_two_coll_bug, "Two collisions", \
      "An open gate or chomper may enable the Kid to go through walls. (Trick 7, 37, 62)") \
    X(fix_infinite_down_bug, "Infinite down", \
      "If a room is linked to itself at the bottom, and the Kid's column has no floors, the game hangs.") \
    X(fix_gate_drawing_bug, "Gate drawing", \
      "When a gate is under another gate, the top of the bottom gate is not visible.") \
    X(fix_bigpillar_climb, "Big pillar climbing", \
      "When climbing up to a floor with a big pillar top behind, turned right, Kid sees through floor.") \
    X(fix_jump_distance_at_edge, "Jump distance at edge", \
      "When climbing up two floors, turning around and jumping upward, the kid falls down. This fix makes the workaround of Trick 25 unnecessary.") \
    X(fix_edge_distance_check_when_climbing, "Edge distance check when climbing", \
      "When climbing to a higher floor, the game unnecessarily checks how far away the edge below is. Sometimes you will \"teleport\" some distance when climbing from firm ground.") \
    X(fix_painless_fall_on_guard, "Painless fall on guard", \
      "Falling from a great height directly on top of guards does not hurt.") \
    X(fix_wall_bump_triggers_tile_below, "Wall bump triggering tile below", \
      "Bumping against a wall may cause a loose floor below to drop, even though it has not been touched. (Trick 18, 34)") \
    X(fix_stand_on_thin_air, "Standing on thin air", \
      "When pressing a loose tile, you can temporarily stand on thin air by standing up from crouching.") \
    X(fix_press_through_closed_gates, "Pressing through closed gates", \
      "Buttons directly to the right of gates can be pressed even though the gate is closed (Trick 1)") \
    X(fix_grab_falling_speed, "Grab falling speed", \
      "By jumping and bumping into a wall, you can sometimes grab a ledge two stories down (which should not be possible).") \
    X(fix_skeleton_chomper_blood, "Skeleton chomper blood", \
      "When chomped, skeletons cause the chomper to become bloody even though skeletons do not have blood.") \
    X(fix_move_after_drink, "Movement after drinking", \
      "Controls do not get released properly when drinking a potion, sometimes causing unintended movements.") \
    X(fix_loose_left_of_potion, "Loose floor left of potion", \
      "A drawing bug occurs when a loose tile is placed to the left of a potion (or sword).") \
    X(fix_guard_following_through_closed_gates, "Guards passing closed gates", \
      "Guards may \"follow\" the kid to the room on the left or right, even though there is a closed gate in between.") \
    X(fix_safe_landing_on_spikes, "Safe landing on spikes", \
      "When landing on the edge of a spikes tile, it is considered safe. (Trick 65)") \
    X(fix_glide_through_wall, "Gliding through walls", \
      "The kid may glide through walls after turning around while running (especially when weightless).") \
    X(fix_drop_through_tapestry, "Dropping through tapestries", \
      "The kid can drop down through a closed gate, when there is a tapestry (doortop) above the gate.") \
    X(fix_land_against_gate_or_tapestry, "Land against gate or tapestry", \
      "When dropping down and landing right in front of a wall, the entire landing animation should normally play. However, when falling against a closed gate or a tapestry(+floor) tile, the animation aborts.") \
    X(fix_unintended_sword_strike, "Unintended sword strike", \
      "Sometimes, the kid may automatically strike immediately after drawing the sword. This especially happens when dropping down from a higher floor and then turning towards the opponent.") \
    X(fix_retreat_without_leaving_room, "Retreat without leaving room", \
      "By repeatedly pressing 'back' in a swordfight, you can retreat out of a room without the room changing. (Trick 35)") \
    X(fix_running_jump_through_tapestry, "Running jumps through tapestries", \
      "The kid can jump through a tapestry with a running jump to the left, if there is a floor above it.") \
    X(fix_push_guard_into_wall, "Pushing guards into walls", \
      "Guards can be pushed into walls, because the game does not correctly check for walls located behind a guard.") \
    X(fix_jump_through_wall_above_gate, "Jump through wall above gate", \
      "By doing a running jump into a wall, you can fall behind a closed gate two floors down. (e.g. skip in Level 7)") \
    X(fix_chompers_not_starting, "Chompers not starting", \
      "If you grab a ledge that is one or more floors down, the chompers on that row will not start.") \
    X(fix_feather_interrupted_by_leveldoor, "Leveldoor interrupting feather fall", \
      "As soon as a level door has completely opened, the feather fall effect is interrupted because the sound stops.") \
    X(fix_offscreen_guards_disappearing, "Offscreen guards disappearing", \
      "Guards will often not reappear in another room if they have been pushed (partly or entirely) offscreen.") \
    X(fix_move_after_sheathe, "Movement after sheathing", \
      "While putting the sword away, if you press forward and down, and then release down, the kid will still duck.") \
    X(fix_hidden_floors_during_flashing, "Hidden floors during flashing", \
      "After uniting with the shadow in level 12, the hidden floors will not appear until after the flashing stops.") \
    X(fix_hang_on_teleport, "Hang on teleport", \
      "By jumping towards one of the bottom corners of the room and grabbing a ledge, you can teleport to the room above.") \
    X(fix_exit_door, "Exit doors", \
      "You can enter closed exit doors after you met the shadow or Jaffar died, or after you opened one of multiple exits.") \
    X(fix_quicksave_during_feather, "Quicksave in feather mode", \
      "You cannot save game while floating in feather mode.") \
    X(fix_caped_prince_sliding_through_gate, "Sliding through closed gate", \
      "If you are using the caped prince graphics, and crouch with your back towards a closed gate on the left edge on the room, then the prince will slide through the gate.") \
    X(fix_doortop_disabling_guard, "Door top disabling guard", \
      "Guards become inactive if they are standing on a door top (with floor), or if the prince is standing on a door top.") \
    X(fix_jumping_over_guard, "Jumping over guard", \
      "Prince can jump over guards with a properly timed running jump.") \
    X(fix_drop_2_rooms_climbing_loose_tile, "Dropping 2 rooms with loose tile", \
      "Prince can fall 2 rooms down while climbing a loose tile in a room above. (Trick 153)") \
    X(fix_falling_through_floor_during_sword_strike, "Dropping through floor striking", \
      "Prince or guard can fall through the floor during a sword strike sequence.") \
    X(fix_register_quick_input, "Fast inputs", \
      "Input is ignored if a button or key is pressed and released between game ticks.") \
    X(fix_turn_running_near_wall, "Run turning near wall", \
      "Ensures Prince safe steps near a wall/gate when facing in an opposite direction.") \
    X(fix_feather_fall_affects_guards, "Feather fall affecting guards", \
      "Feather fall should not affect guards, because only the prince can drink the feather fall potion.") \
    X(fix_one_hp_stops_blinking, "One hit point stops blinking", \
      "If the prince has only one hit point when he defeats Jaffar, it stops blinking.") \
    X(fix_dead_floating_in_air, "Dead bodies floating in the air", \
      "If the prince or a guard falls to his death onto a loose floor, the floor drops, but the body stays there in the air.")
#define PRINCE_FIX_COUNT 48
