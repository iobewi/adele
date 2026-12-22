/* ESP32-S3 / esp-hal 1.1.1: V3 linker-hook reference.
 * Included INSIDE .rwtext by esp-hal, not a standalone linker script.
 * Capture Xtensa text and matching literal pools before the flash sections.
 * Recheck ELF/map on each actual application build; LTO may rename/in-line
 * functions and introduce other transitive callees.
 */
*(.literal.*attitude_estimator* .text.*attitude_estimator*)
*(.literal.*pid_core* .text.*pid_core*)
*(.literal.*balance_control* .text.*balance_control*)
*(.literal.__*ti3 .text.__*ti3)
