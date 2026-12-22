/* ESP32-S3 / esp-hal 1.1.1: ATT-08-R2 control-path placement.
 * Included INSIDE .rwtext by esp-hal, not a standalone linker script.
 * Match text and Xtensa literal pools together. R7 found that the wide
 * division wrapper alone did not cover its body, nor core's Ord::clamp.
 * The application must also place its clock callback and transitive
 * dependencies in internal memory; verify each actual ELF/map.
 */
*(.literal.*attitude_estimator* .text.*attitude_estimator*)
*(.literal.*pid_core* .text.*pid_core*)
*(.literal.*balance_control* .text.*balance_control*)
*(.literal.__*ti3 .text.__*ti3)
*(.literal.*specialized_div_rem* .text.*specialized_div_rem*)
*(.literal.*Ord*clamp* .text.*Ord*clamp*)
