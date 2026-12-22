/* ESP32-S3 / esp-hal 1.1.1: ATT-08-R2 control-image constants.
 * Included INSIDE .data by esp-hal, before the flash .rodata output.
 * Intentionally capture all ordinary read-only input sections in the
 * dedicated control image: anonymous/merged constants cannot reliably be
 * attributed to a crate by name. Initialized data is loaded into DRAM.
 * Re-evaluate the memory budget if large models or other assets are added;
 * any future exclusion requires a renewed control-path dependency audit.
 */
*(.rodata .rodata.*)
