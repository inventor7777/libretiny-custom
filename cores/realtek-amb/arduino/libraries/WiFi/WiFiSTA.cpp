/* Copyright (c) Kuba Szczodrzyński 2022-04-25. */

#include "WiFiPrivate.h"
#include <libretiny.h>

static bool connectStation(WiFiClass *cls, const uint8_t *bssid, EventInfo &eventInfo);

static bool saveStationBssid(WiFiNetworkInfo &info, const uint8_t *bssid) {
	if (!bssid || info.bssid == bssid)
		return true;
	if (!info.bssid)
		info.bssid = static_cast<uint8_t *>(malloc(ETH_ALEN));
	if (!info.bssid)
		return false;
	memcpy(info.bssid, bssid, ETH_ALEN);
	return true;
}

#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
static SemaphoreHandle_t stationMutex = xSemaphoreCreateRecursiveMutex();

struct StationJoin {
	WiFiClass *wifi;
	bool hasBssid;
	uint8_t bssid[ETH_ALEN];
};

struct StationShutdown {
	bool disconnect;
	bool wifiOff;
	WiFiMode mode = WIFI_MODE_MAX;
};

static StationJoin stationJoin;
static StationShutdown stationShutdown;
static TaskHandle_t stationWorker;

StationOperation::StationOperation(TickType_t wait)
	: locked(stationMutex && xSemaphoreTakeRecursive(stationMutex, wait) == pdTRUE) {}

StationOperation::~StationOperation() {
	unlock();
}

void StationOperation::unlock() {
	if (locked) {
		locked = false;
		xSemaphoreGiveRecursive(stationMutex);
	}
}

bool stationJoinPending() {
	return stationWorker && stationWorker != xTaskGetCurrentTaskHandle();
}

bool deferStationShutdown(bool disconnect, bool wifiOff, WiFiMode mode) {
	taskENTER_CRITICAL();
	const bool deferred = stationJoinPending();
	if (deferred) {
		stationShutdown.disconnect |= disconnect;
		stationShutdown.wifiOff |= wifiOff;
		if (mode != WIFI_MODE_MAX)
			stationShutdown.mode = mode;
	}
	taskEXIT_CRITICAL();
	return deferred;
}

static void runStationJoin(void *) {
	// The submitting task sets stationWorker before releasing the lock.
	{ StationOperation operation(portMAX_DELAY); }
	WiFiClass *wifi = stationJoin.wifi;
	const uint8_t *bssid = stationJoin.hasBssid ? stationJoin.bssid : nullptr;
	EventInfo eventInfo = {};
	bool connected = connectStation(wifi, bssid, eventInfo);
	EventId event = ARDUINO_EVENT_WIFI_STA_GOT_IP;
	if (!connected) {
		auto &failure = eventInfo.wifi_sta_disconnected;
		const char *ssid = static_cast<WiFiData *>(wifi->data)->sta.ssid;
		failure.ssid_len = strlen(ssid);
		memcpy(failure.ssid, ssid, failure.ssid_len);
		if (bssid)
			memcpy(failure.bssid, bssid, ETH_ALEN);
		failure.reason = WIFI_REASON_CONNECTION_FAIL;
		event = ARDUINO_EVENT_WIFI_STA_DISCONNECTED;
	}

	bool cancelled = false;
	{
		StationOperation operation(portMAX_DELAY);
		for (;;) {
			taskENTER_CRITICAL();
			const StationShutdown shutdown = stationShutdown;
			if (!shutdown.disconnect && shutdown.mode == WIFI_MODE_MAX) {
				stationWorker = nullptr;
				operation.unlock();
				taskEXIT_CRITICAL();
				break;
			}
			stationShutdown = {};
			taskEXIT_CRITICAL();

			// A separate mode-off request can arrive while disconnect is running.
			cancelled = true;
			if (shutdown.disconnect)
				wifi->disconnect(shutdown.wifiOff && shutdown.mode == WIFI_MODE_MAX);
			if (shutdown.mode != WIFI_MODE_MAX)
				wifi->mode(shutdown.mode);
		}
	}
	if (!cancelled)
		wifi_indication(WIFI_EVENT_CONNECT, (char *)&eventInfo, event, -2);
	vTaskDelete(nullptr);
}

static bool startStationJoin(WiFiClass *cls, const uint8_t *bssid) {
	if (!saveStationBssid(cDATA->sta, bssid))
		return false;

	stationJoin.wifi = cls;
	stationJoin.hasBssid = bssid != nullptr;
	if (bssid)
		memcpy(stationJoin.bssid, bssid, ETH_ALEN);
	TaskHandle_t worker;
	if (xTaskCreate(runStationJoin, "wifijoin", 1024, nullptr, tskIDLE_PRIORITY + 1, &worker) == pdPASS) {
		taskENTER_CRITICAL();
		stationWorker = worker;
		taskEXIT_CRITICAL();
		return true;
	}

	LT_EM(WIFI, "Failed to create WiFi join task");
	return false;
}
#endif

WiFiStatus WiFiClass::begin(
	const char *ssid,
	const char *passphrase,
	int32_t channel,
	const uint8_t *bssid,
	bool connect
) {
#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
	StationOperation operation;
	if (!operation || stationJoinPending())
		return WL_CONNECT_FAILED;
#endif
	if (!enableSTA(true))
		return WL_CONNECT_FAILED;
	if (!validate(ssid, passphrase))
		return WL_CONNECT_FAILED;

	LT_HEAP_I();

	WiFiNetworkInfo &info = DATA->sta;
#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
	const bool restoring = info.ssid == ssid;
#endif
	if (info.ssid != ssid)
		// free network info, if not called from restoreSTAConfig()
		resetNetworkInfo(info);

	if (info.ssid != ssid)
		info.ssid = strdup(ssid);
	if (!info.ssid)
		return WL_CONNECT_FAILED;
	info.channel = channel;
	info.auth	 = RTW_SECURITY_OPEN;

	if (passphrase) {
		if (info.password != passphrase)
			info.password = strdup(passphrase);
		if (!info.password)
			return WL_CONNECT_FAILED;
		info.auth = RTW_SECURITY_WPA2_AES_PSK;
	}

#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
	// Existing callers use WL_CONNECTED to accept the request before waiting for events.
	if (!restoring)
		return startStationJoin(this, bssid) ? WL_CONNECTED : WL_CONNECT_FAILED;
#endif
	return reconnect(bssid) ? WL_CONNECTED : WL_CONNECT_FAILED;
}

bool WiFiClass::config(IPAddress localIP, IPAddress gateway, IPAddress subnet, IPAddress dns1, IPAddress dns2) {
#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
	StationOperation operation;
	if (!operation || stationJoinPending())
		return false;
#endif
	if (!enableSTA(true))
		return false;
	WiFiNetworkInfo &info = DATA->sta;

	struct ip_addr d1, d2;
	d1.addr = info.dns1 = dns1;
	d2.addr = info.dns2 = dns2;
	if (d1.addr)
		dns_setserver(0, &d1);
	if (d2.addr)
		dns_setserver(0, &d2);

	if (!localIP[0]) {
		info.localIP = 0;
		LwIP_DHCP(0, DHCP_START);
		return true;
	}
	struct netif *ifs = NETIF_RTW_STA;
	struct ip_addr ipaddr, netmask, gw;
	ipaddr.addr = info.localIP = localIP;
	netmask.addr = info.subnet = subnet;
	gw.addr = info.gateway = gateway;
	netif_set_addr(ifs, &ipaddr, &netmask, &gw);
	LwIP_DHCP(0, DHCP_STOP);
	return true;
}

// Enable or disable partial scan for a specific channel
static void set_pscan_channel(uint8_t channel, bool enable) {
	uint8_t channel_list[1] = {channel};
	uint8_t pscan_config[1] = {enable ? (PSCAN_ENABLE | PSCAN_FAST_SURVEY) : 0};
	wifi_set_pscan_chan(channel_list, pscan_config, 1);
}

bool WiFiClass::reconnect(const uint8_t *bssid) {
#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
	StationOperation operation;
	if (!operation || stationJoinPending())
		return false;
#endif
	if (!saveStationBssid(DATA->sta, bssid))
		return false;
	EventInfo eventInfo = {};
	if (!connectStation(this, bssid, eventInfo))
		return false;
	wifi_indication(WIFI_EVENT_CONNECT, (char *)&eventInfo, ARDUINO_EVENT_WIFI_STA_GOT_IP, -2);
	return true;
}

static bool connectStation(WiFiClass *cls, const uint8_t *bssid, EventInfo &eventInfo) {
	int ret;
	uint8_t dhcpRet;
	WiFiNetworkInfo &info = cDATA->sta;
	int passwordLength = info.password ? strlen(info.password) : 0;

	LT_IM(WIFI, "Connecting to %s (bssid=%p)", info.ssid, bssid);
	DIAG_PRINTF_DISABLE();

	wext_set_ssid(WLAN0_NAME, (uint8_t *)"-", 1);

	// Feed watchdog before potentially long-blocking connect
	lt_wdt_feed();

	if (!bssid) {
		ret = wifi_connect(
			info.ssid,
			(rtw_security_t)info.auth,
			info.password,
			strlen(info.ssid),
			passwordLength,
			-1,
			NULL
		);
	} else {
		// If we have both BSSID and channel, use partial scan for faster connection
		if (info.channel > 0) {
			set_pscan_channel(info.channel, true);
		}
		ret = wifi_connect_bssid(
			(unsigned char *)bssid,
			info.ssid,
			(rtw_security_t)info.auth,
			info.password,
			ETH_ALEN,
			strlen(info.ssid),
			passwordLength,
			-1,
			NULL
		);
		// Reset partial scan config
		if (info.channel > 0) {
			set_pscan_channel(info.channel, false);
		}
	}

	// Feed watchdog after connect, before DHCP
	lt_wdt_feed();

	if (ret != RTW_SUCCESS) {
		LT_EM(WIFI, "Connection failed; ret=%d", ret);
		goto error;
	}

	// Run DHCP only if not using static IP configuration
	if (!info.localIP) {
		dhcpRet = LwIP_DHCP(0, DHCP_START);
		// Feed watchdog after DHCP
		lt_wdt_feed();
		if (dhcpRet != DHCP_ADDRESS_ASSIGNED) {
			LT_EM(WIFI, "DHCP failed; dhcpRet=%d", dhcpRet);
			wifi_disconnect();
			goto error;
		}
	}

	LT_HEAP_I();
	eventInfo.got_ip.ip_info.ip.addr	   = cls->localIP();
	eventInfo.got_ip.ip_info.gw.addr	   = cls->gatewayIP();
	eventInfo.got_ip.ip_info.netmask.addr = cls->subnetMask();
	eventInfo.got_ip.ip_changed		   = true;

	DIAG_PRINTF_ENABLE();
	return true;
error:
	DIAG_PRINTF_ENABLE();
	return false;
}

bool WiFiClass::disconnect(bool wifiOff) {
#if LT_RTL8720C && defined(LT_WIFI_ASYNC_JOIN)
	if (deferStationShutdown(true, wifiOff))
		return true;
	StationOperation operation;
	if (!operation || stationJoinPending())
		return false;
#endif
	free(DATA->sta.ssid);
	DATA->sta.ssid = NULL;
	int ret		   = wifi_disconnect();
	if (wifiOff)
		enableSTA(false);
	return ret == RTW_SUCCESS;
}

bool WiFiClass::setAutoReconnect(bool autoReconnect) {
	return wifi_set_autoreconnect(autoReconnect) == RTW_SUCCESS;
}

bool WiFiClass::getAutoReconnect() {
	bool autoReconnect;
	wifi_get_autoreconnect((uint8_t *)&autoReconnect);
	return autoReconnect;
}

IPAddress WiFiClass::localIP() {
	if (!wifi_mode)
		return IPAddress();
	return netif_ip_addr4(NETIF_RTW_STA)->addr;
}

uint8_t *WiFiClass::macAddress(uint8_t *mac) {
	if ((getMode() & WIFI_MODE_STA) == 0) {
		lt_get_device_mac(mac);
		return mac;
	}
	memcpy(mac, NETIF_RTW_STA.hwaddr, ETH_ALEN);
	return mac;
}

IPAddress WiFiClass::subnetMask() {
	return netif_ip_netmask4(NETIF_RTW_STA)->addr;
}

IPAddress WiFiClass::gatewayIP() {
	return netif_ip_gw4(NETIF_RTW_STA)->addr;
}

IPAddress WiFiClass::dnsIP(uint8_t dns_no) {
	return dns_getserver(0)->addr;
}

IPAddress WiFiClass::broadcastIP() {
	return LwIP_GetBC(NETIF_RTW_STA);
}

const char *WiFiClass::getHostname() {
	return netif_get_hostname(NETIF_RTW_STA);
}

bool WiFiClass::setHostname(const char *hostname) {
	netif_set_hostname(NETIF_RTW_STA, (char *)storeHostname(staHostname, hostname));
	return true;
}

bool WiFiClass::setMacAddress(const uint8_t *mac) {
	return wifi_set_mac_address((char *)mac) == RTW_SUCCESS;
}

const String WiFiClass::SSID() {
	if (!isConnected())
		return "";
	wifi_get_setting(NETNAME_STA, &wifi_setting);
	return (char *)wifi_setting.ssid;
}

const String WiFiClass::psk() {
	if (!isConnected() || !DATA->sta.password)
		return "";
	return DATA->sta.password;
}

uint8_t *WiFiClass::BSSID() {
	WiFiNetworkInfo &info = DATA->sta;
	if (!info.bssid)
		info.bssid = (uint8_t *)malloc(ETH_ALEN);
	wext_get_bssid(NETNAME_STA, info.bssid);
	return info.bssid;
}

int8_t WiFiClass::RSSI() {
	int rssi = 0;
	wifi_get_rssi(&rssi);
	return rssi;
}

WiFiAuthMode WiFiClass::getEncryption() {
	wifi_get_setting(NETNAME_STA, &wifi_setting);
	return securityTypeToAuthMode(wifi_setting.security_type);
}
