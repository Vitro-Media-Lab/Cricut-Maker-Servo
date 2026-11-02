#include "settings.h"
#include "numfmt.h"
#include <string.h>

#define SET_INFO(name, id, dec, mn, mx, def, fl) { id, dec, fl, mn, mx, def },
const setting_info_t g_setting_info[S_COUNT] = { SETTINGS_TABLE(SET_INFO) };
#undef SET_INFO

int32_t g_set[S_COUNT];
uint32_t g_settings_version;

void settings_defaults(void)
{
    for (int i = 0; i < S_COUNT; i++) g_set[i] = g_setting_info[i].def;
    g_settings_version++;
}

int settings_find(int id)
{
    for (int i = 0; i < S_COUNT; i++)
        if (g_setting_info[i].id == id) return i;
    return -1;
}

int settings_set_text(int id, const char *text)
{
    int i = settings_find(id);
    if (i < 0) return 3;
    const setting_info_t *s = &g_setting_info[i];
    int32_t v;
    const char *p = text;
    if (!parse_fixed(&p, s->dec, &v) || *p != 0) return 2;
    if (v < s->min || v > s->max) return 33;
    if (g_set[i] != v) {
        g_set[i] = v;
        g_settings_version++;
    }
    return 0;
}

int settings_format(char *buf, int index)
{
    const setting_info_t *s = &g_setting_info[index];
    int n = 0;
    buf[n++] = '$';
    char num[16];
    int k = fmt_fixed(num, s->id, 0);
    memcpy(buf + n, num, (size_t)k); n += k;
    buf[n++] = '=';
    k = fmt_fixed(num, g_set[index], s->dec);
    memcpy(buf + n, num, (size_t)k); n += k;
    buf[n] = 0;
    return n;
}
