#pragma once
#include <cstdio>
#define ESP_LOGE(t,f,...) printf("[E][%s] " f "\n",t,##__VA_ARGS__)
#define ESP_LOGW(t,f,...) printf("[W][%s] " f "\n",t,##__VA_ARGS__)
#define ESP_LOGI(t,f,...) printf("[I][%s] " f "\n",t,##__VA_ARGS__)
#define ESP_LOGD(t,f,...) do{ if(g_show_frames) printf("[D][%s] " f "\n",t,##__VA_ARGS__);}while(0)
extern bool g_show_frames;
