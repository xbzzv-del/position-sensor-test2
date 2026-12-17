successfully downloaded text file (SHA: a008200d82e7c5566f00f0f770d5d00436157b82)/**
 ******************************************************************************
 * @file    iolink_app.c
 * @brief   Application: establish IO-Link communication with the
 *          P+F ENA36IL-R***-IO-Link encoder, read out identification
 *          (VendorID via Direct Parameter Page 1, SerialNumber via ISDU
 *          index 0x0015) and periodically stream the position register
 *          (cyclic process data).
 ******************************************************************************
 */
#include "iolink_app.h"
#include "iolink_master.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define APP_POWERUP_DELAY_MS 200u   /* L+ settling before the first wake-up */
#define APP_RETRY_DELAY_MS   1000u  /* between failed establish attempts    */
#define APP_PRINT_PERIOD_MS 100u    /* position print interval on the debug UART */

#define IOL_MAX_PD 32u               /* max process-data octets buffered    */

/* ISDU indices (Table B.8) */
#define IOL_IDX_SERIAL_NUMBER 0x0015u

typedef enum {
	APP_STATE_POWERUP,
	APP_STATE_ESTABLISH,
	APP_STATE_IDENTIFY,
	APP_STATE_OPERATE,
	APP_STATE_RETRY
} app_state_t;

static UART_HandleTypeDef *app_dbg_uart = NULL;
static app_state_t app_state = APP_STATE_POWERUP;
static uint32_t app_state_until = 0u; /* HAL_GetTick deadline     */
static uint8_t app_pd[IOL_MAX_PD]; /* latest process data      */
static uint32_t app_last_cycle = 0u;
static uint32_t app_last_print = 0u;
static uint32_t app_ok_cycles = 0u;
static uint32_t app_err_cycles = 0u;

/* ------------------------------------------------------------------------ */
/* Debug printing                                                            */
/* ------------------------------------------------------------------------ */
static void dbg_print(const char *fmt, ...) {
	char buf[160];
	va_list ap;

	if (app_dbg_uart == NULL) {
		return;
	}
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n > 0) {
		(void) HAL_UART_Transmit(app_dbg_uart, (uint8_t*) buf,
				(uint16_t) ((n < (int) sizeof(buf)) ? n : (int) sizeof(buf) - 1),
				100u);
	}
}

/* ------------------------------------------------------------------------ */
/* Application                                                              */
/* ------------------------------------------------------------------------ */

void iolink_app_init(UART_HandleTypeDef *iol_uart, UART_HandleTypeDef *dbg_uart) {
	app_dbg_uart = dbg_uart;
	iolink_master_attach(iol_uart);

	dbg_print("\r\n\r\n=== IO-Link master (ENA36IL) ===\r\n");

	app_state = APP_STATE_POWERUP;
	app_state_until = HAL_GetTick() + APP_POWERUP_DELAY_MS;
}

/** Identification: VendorID/DeviceID are already known from DPP1; the serial
 *  number is fetched through a segmented ISDU read of index 0x0015. */
static void app_identify(void) {
	const iol_device_info_t *info = iolink_master_info();

	dbg_print("Device established @ %lu baud (IO-Link rev 0x%02X)\r\n",
			(unsigned long) info->baud, info->revision_id);
	dbg_print("  VendorID   : 0x%04X\r\n", info->vendor_id);
	dbg_print("  DeviceID   : 0x%06lX\r\n", (unsigned long) info->device_id);
	dbg_print("  MinCycle   : %lu.%lu ms\r\n",
			(unsigned long) (iolink_master_min_cycle_ms()),
			(unsigned long) (info->min_cycle_100us % 10u));
	dbg_print("  PD-in len  : %u octets (M-seq code %u, od %u)\r\n",
			info->pd_in_len, info->operate_mseq_code, info->od_len);

	if (info->isdu_supported) {
		uint8_t serial[20];
		uint8_t serial_len = (uint8_t) sizeof(serial);
		uint16_t isdu_error = 0u;

		iol_result_t res = iolink_master_isdu_read(IOL_IDX_SERIAL_NUMBER, 0u,
				serial, &serial_len, &isdu_error);
		if (res == IOL_OK) {
			/* StringT payload: first octet = string length, then ASCII */
			if ((serial_len >= 2u) && (serial[0] > 0u)
					&& (serial[0] < serial_len)) {
				uint8_t len = serial[0];
				char txt[20];
				memcpy(txt, &serial[1], len);
				txt[len] = '\0';
				dbg_print("  Serial     : %s\r\n", txt);
			} else {
				dbg_print("  Serial     : raw %u octets:", serial_len);
				for (uint8_t i = 0u; i < serial_len; i++) {
					dbg_print(" %02X", serial[i]);
				}
				dbg_print("\r\n");
			}
		} else {
			dbg_print(
					"  Serial     : ISDU read failed (%d, ISDU error 0x%04X)\r\n",
					(int) res, isdu_error);
		}
	} else {
		dbg_print("  Serial     : device has no ISDU channel\r\n");
	}
	dbg_print("Entering cyclic operation...\r\n");
}

void iolink_app_poll(void) {
	uint32_t now = HAL_GetTick();
	const iol_device_info_t *info = iolink_master_info();
	iol_result_t res;
	switch (app_state) {
	case APP_STATE_POWERUP:
		if ((int32_t) (now - app_state_until) >= 0) {
			app_state = APP_STATE_ESTABLISH;
		}
		break;
	case APP_STATE_ESTABLISH:
		iol_device_info_t info_out;
		res = iolink_master_establish(&info_out);
		if (res == IOL_OK) {
			app_identify();
			app_state = APP_STATE_OPERATE;
			app_last_cycle = 0u;
			app_last_print = 0u;
		} else {
			dbg_print("Establish failed (%d), C/Q after WURQ: %s, last probe: %s, retrying...\r\n",
			(int) res, iolink_master_cq_idle_high() ? "HIGH" : "LOW",
				iolink_master_last_phy_error());
			app_state = APP_STATE_RETRY;
			app_state_until = now + APP_RETRY_DELAY_MS;
		}
		break;
	case APP_STATE_RETRY:
		if ((int32_t) (now - app_state_until) >= 0) {
			app_state = APP_STATE_ESTABLISH;
		}
		break;
	case APP_STATE_IDENTIFY:
		/* handled inline after establish */
		app_state = APP_STATE_OPERATE;
		break;
	case APP_STATE_OPERATE:
	default:
		/* Pace the cyclic exchange at (at least) the device min cycle time */
		if ((app_last_cycle != 0u)
				&& ((now - app_last_cycle) < iolink_master_min_cycle_ms())) {
			break;
		}
		app_last_cycle = now;

		uint8_t flags = 0u;
		res = iolink_master_cycle(app_pd, &flags);

		if (res == IOL_OK) {
			app_ok_cycles++;
			if ((flags & 0x40u) != 0u) /* PD invalid flag */
			{
				break;
			}
			if ((flags & 0x80u) != 0u) /* event pending */
			{
				dbg_print("[event pending, CKS=0x%02X]\r\n", flags);
			}

			if ((now - app_last_print) >= APP_PRINT_PERIOD_MS) {
				app_last_print = now;
				uint32_t position = ((uint32_t) app_pd[0] << 24)
						| ((uint32_t) app_pd[1] << 16)
						| ((uint32_t) app_pd[2] << 8) | (uint32_t) app_pd[3];
				dbg_print("pos=%10lu  raw:", (unsigned long) position);
				for (uint8_t i = 0u; i < info->pd_in_len; i++) {
					dbg_print(" %02X", app_pd[i]);
				}
				dbg_print("  [ok %lu / err %lu]\r\n",
						(unsigned long) app_ok_cycles,
						(unsigned long) app_err_cycles);
			}
		} else {
			app_err_cycles++;
			if (app_err_cycles == 1u) /* print only the first error in a row */
			{
				dbg_print("Cycle error %d, re-establishing link\r\n",
						(int) res);
			}
			if (app_err_cycles >= 3u) {
				app_state = APP_STATE_RETRY;
				app_state_until = now + APP_RETRY_DELAY_MS;
				app_err_cycles = 0u;
			}
		}
		break;
	}
}
