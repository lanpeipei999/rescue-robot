#ifndef CLI_TELEMETRY_H
#define CLI_TELEMETRY_H

void cli_print_boot_banner(void);
void cli_print_help(int detailed);
void cli_print_vbat_detail(void);
void cli_print_dashboard(void);
void cli_poll_commands(void);

#endif /* CLI_TELEMETRY_H */
