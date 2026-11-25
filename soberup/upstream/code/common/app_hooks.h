#ifndef APP_HOOKS_H
#define APP_HOOKS_H
/* Integration owns menu/Flash prompts; motion owns the immediate stop. */
void app_on_motion_stop(void);
int app_motion_enabled(void);
#endif
