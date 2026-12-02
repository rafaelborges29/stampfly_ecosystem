/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 * Part of StampFly Ecosystem (SILS host bench — ESP-IDF host platform).
 */

/**
 * @file sils_net.h
 * @brief Hooks of the opt-in localhost network (SILS_EMU_NET, net_host.cpp)
 *        for the socket, event and WiFi shims.
 *        任意のローカルホスト網（SILS_EMU_NET、net_host.cpp）へのフック。
 *        ソケット・イベント・WiFi の各シムが使う。
 *
 * Weak, so a host program that does not link net_host.cpp (the smoke tests)
 * sees null and stays inert. Not on Windows (weak symbols under MinGW are not
 * reliable): there the SILS has no network.
 * weak 宣言なので net_host.cpp をリンクしないホストプログラム（smoke 等）では
 * null になり inert のまま。Windows（MinGW の weak は当てにならない）では網なし。
 */

#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#if !defined(_WIN32)
#define SILS_NET_WEAK __attribute__((weak))
int  sils_net_enabled(void) SILS_NET_WEAK;
int  sils_net_socket(int type) SILS_NET_WEAK;
int  sils_net_bind(int s, uint32_t ip_be, uint16_t port_be) SILS_NET_WEAK;
int  sils_net_connect(int s, uint32_t ip_be, uint16_t port_be) SILS_NET_WEAK;
int  sils_net_listen(int s, int backlog) SILS_NET_WEAK;
int  sils_net_setsockopt(int s, int level, int option, const void* value, uint32_t length) SILS_NET_WEAK;
int  sils_net_fcntl(int s, int command, int argument) SILS_NET_WEAK;
int  sils_net_close(int s) SILS_NET_WEAK;
int  sils_net_shutdown(int s, int how) SILS_NET_WEAK;
long sils_net_recvfrom(int s, void* buf, size_t len, int flags, uint32_t* ip_be, uint16_t* port_be) SILS_NET_WEAK;
long sils_net_sendto(int s, const void* buf, size_t len, int flags, int has_to, uint32_t ip_be, uint16_t port_be) SILS_NET_WEAK;
int  sils_net_accept(int s, uint32_t* ip_be, uint16_t* port_be) SILS_NET_WEAK;
// The WiFi events the firmware waits for (WIFI_EVENT_AP_START): handlers are
// kept, and esp_wifi_start() in AP mode delivers the start event to them.
// ファームが待つ WiFi イベント（WIFI_EVENT_AP_START）: ハンドラを保持し、AP
// モードの esp_wifi_start() が開始イベントを届ける。
void sils_net_event_register(const char* base, int32_t id, void* handler, void* arg) SILS_NET_WEAK;
void sils_net_wifi_mode(int mode) SILS_NET_WEAK;
void sils_net_wifi_start(void) SILS_NET_WEAK;
static inline int sils_net_on(void) { return sils_net_enabled && sils_net_enabled(); }
#else
static inline int sils_net_on(void) { return 0; }
#define sils_net_socket(t) (-1)
#define sils_net_bind(s, i, p) (-1)
#define sils_net_connect(s, i, p) (-1)
#define sils_net_listen(s, b) (-1)
#define sils_net_setsockopt(s, l, o, v, n) (-1)
#define sils_net_fcntl(s, c, a) (-1)
#define sils_net_close(s) (-1)
#define sils_net_shutdown(s, h) (-1)
#define sils_net_recvfrom(s, b, l, f, i, p) (-1L)
#define sils_net_sendto(s, b, l, f, h, i, p) (-1L)
#define sils_net_accept(s, i, p) (-1)
#define sils_net_event_register(b, i, h, a) ((void)0)
#define sils_net_wifi_mode(m) ((void)0)
#define sils_net_wifi_start() ((void)0)
#endif

#ifdef __cplusplus
}
#endif
