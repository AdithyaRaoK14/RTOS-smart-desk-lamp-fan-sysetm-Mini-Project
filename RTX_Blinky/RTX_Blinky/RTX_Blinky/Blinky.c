/*----------------------------------------------------------------------------
 *  Smart Desk Fan + Lamp - RTOS Mini Project (Simulated Sensors + Ceiling Protocols)
 *
 *  Board: MCB2378 (LPC2378) with Keil uVision4 + ULINK2 EDU
 *
 *  Demonstrates:
 *   - Periodic tasks (Temp + Light)
 *   - Semaphore with timeout (ADC/bus)
 *   - Mailbox with timeout
 *   - Mutex with priority inheritance
 *   - Event flags
 *   - Simulated ICPP (Immediate Ceiling Priority Protocol)
 *   - Simulated OCPP (Original Ceiling Priority Protocol)
 *----------------------------------------------------------------------------*/

#include <RTL.h>
#include <LPC23xx.H>
#include "LCD.h"
#include <stdio.h>
#include <string.h>

/* ---------------- Task IDs ---------------- */
OS_TID t_temp;
OS_TID t_light;
OS_TID t_display;
OS_TID t_logger;

/* ---------------- Event Flags -------------- */
#define EVT_TEMP_UPDATE   0x0001
#define EVT_LIGHT_UPDATE  0x0002

/* ---------------- GPIO Mapping ------------- */
#define LED_FAN_MASK    0x0F   /* P2.0–P2.3 = Fan indicator LEDs */
#define LED_LAMP_MASK   0x70   /* P2.4–P2.6 = Lamp indicator LEDs */
#define LED_STATUS      0x80   /* P2.7 = Status blink */

/* ---------------- Shared State ------------- */
volatile unsigned int sensor_temp = 25;
volatile unsigned int sensor_light = 60;
volatile unsigned char fan_on = 0;
volatile unsigned char lamp_on = 0;

/* ---------------- RTOS Objects ------------- */
OS_MUT mut_lcd;
OS_MUT mut_ceiling;          /* protects simulated ceiling system */
OS_SEM sem_sensors;
#define MSGBOX_SIZE 5
void *msgbox[MSGBOX_SIZE];
#define LOG_MSG_LEN 40
static char log_pool[MSGBOX_SIZE][LOG_MSG_LEN];
static int log_put = 0;

/* ---------------- Thresholds ---------------- */
#define TEMP_HIGH  30
#define TEMP_LOW   27
#define LIGHT_LOW  40

/* ---------------- Ceiling Management ---------------- */
volatile OS_TID ceiling_owner = 0;  /* who owns ICPP resource */
volatile int system_ceiling = 0;    /* global ceiling for OCPP */

/* For OCPP demo: priority mapping table */
#define MAX_TASKS 10
typedef struct { OS_TID tid; int prio; } TASK_INFO;
static TASK_INFO task_list[MAX_TASKS];
static int task_count = 0;

/* Register task ID and its base priority */
void register_task(OS_TID tid, int prio) {
  if (task_count < MAX_TASKS) {
    task_list[task_count].tid = tid;
    task_list[task_count].prio = prio;
    task_count++;
  }
}

/* Find base priority */
int get_prio(OS_TID tid) {
  int i;   /* Declare variable before the loop */
  for (i = 0; i < task_count; i++) {
    if (task_list[i].tid == tid)
      return task_list[i].prio;
  }
  return 99;  /* not found */
}


/* ---------- Simulated ICPP ---------- */
int icpp_acquire(OS_TID self) {
  if (os_mut_wait(&mut_ceiling, 0xffff) != OS_R_OK) return 0;
  if (ceiling_owner == 0) {
    ceiling_owner = self;
    os_mut_release(&mut_ceiling);
    return 1;  /* success */
  }
  os_mut_release(&mut_ceiling);
  return 0; /* fail, someone owns it */
}

void icpp_release(OS_TID self) {
  if (os_mut_wait(&mut_ceiling, 0xffff) != OS_R_OK) return;
  if (ceiling_owner == self) ceiling_owner = 0;
  os_mut_release(&mut_ceiling);
}

/* ---------- Simulated OCPP ---------- */
int ocpp_acquire(OS_TID self, int resource_ceiling) {
  int my_prio = get_prio(self);
  int ok = 0;
  if (os_mut_wait(&mut_ceiling, 0xffff) != OS_R_OK) return 0;

  if ((system_ceiling == 0 || my_prio <= system_ceiling) && my_prio <= resource_ceiling) {
    system_ceiling = resource_ceiling; /* raise ceiling */
    ok = 1;
  }

  os_mut_release(&mut_ceiling);
  return ok;
}

void ocpp_release(OS_TID self, int resource_ceiling) {
  if (os_mut_wait(&mut_ceiling, 0xffff) != OS_R_OK) return;
  if (system_ceiling == resource_ceiling) system_ceiling = 0;
  os_mut_release(&mut_ceiling);
}

/* ---------------- Helper LED Functions ------ */
void update_fan_leds(int level) {
  unsigned int bits;
  switch (level) {
    case 0: bits = 0x01; break;
    case 1: bits = 0x03; break;
    case 2: bits = 0x07; break;
    case 3: bits = 0x0F; break;
    default: bits = 0x01; break;
  }
  FIO2CLR = LED_FAN_MASK;
  FIO2SET = bits & LED_FAN_MASK;
}

void update_lamp_leds(int level) {
  unsigned int bits;
  switch (level) {
    case 0: bits = 0x00; break;
    case 1: bits = 0x10; break;
    case 2: bits = 0x30; break;
    case 3: bits = 0x70; break;
    default: bits = 0x10; break;
  }
  FIO2CLR = LED_LAMP_MASK;
  FIO2SET = bits & LED_LAMP_MASK;
}

/* ---------------- Temperature Task (ICPP) ---------------- */
__task void temp_task(void) {
  unsigned int temp = 25;
  unsigned char rising = 1;
  int fan_level;
  int idx;
  OS_TID self = os_tsk_self();

  for (;;) {
    if (rising) temp++; else temp--;
    if (temp >= 40) rising = 0;
    if (temp <= 20) rising = 1;

    if (os_sem_wait(&sem_sensors, 50) == OS_R_OK) {
      sensor_temp = temp;
      os_sem_send(&sem_sensors);
    }

    if (temp < 25) fan_level = 0;
    else if (temp < 30) fan_level = 1;
    else if (temp < 35) fan_level = 2;
    else fan_level = 3;

    /* ---- ICPP protected LED update ---- */
    while (!icpp_acquire(self)) os_dly_wait(5);
    update_fan_leds(fan_level);
    icpp_release(self);
    /* ----------------------------------- */

    if (!fan_on && temp >= TEMP_HIGH) fan_on = 1;
    else if (fan_on && temp <= TEMP_LOW) fan_on = 0;

    idx = log_put % MSGBOX_SIZE;
    sprintf(log_pool[idx], "Temp:%dC Fan:%d", temp, fan_on);
    if (os_mbx_send(&msgbox, (void*)log_pool[idx], 40) == OS_R_OK)
      log_put++;

    os_evt_set(EVT_TEMP_UPDATE, t_display);
    os_dly_wait(150);
  }
}

/* ---------------- Light Task (OCPP) ---------------- */
__task void light_task(void) {
  unsigned int light = 50;
  unsigned char darkening = 1;
  int lamp_level;
  int idx;
  OS_TID self = os_tsk_self();
  const int LAMP_CEILING = 4;  /* resource ceiling */

  for (;;) {
    if (darkening) light += 5; else light -= 5;
    if (light >= 90) darkening = 0;
    if (light <= 10) darkening = 1;

    if (os_sem_wait(&sem_sensors, 50) == OS_R_OK) {
      sensor_light = light;
      os_sem_send(&sem_sensors);
    }

    if (!lamp_on && light >= LIGHT_LOW) lamp_on = 1;
    else if (lamp_on && light < LIGHT_LOW) lamp_on = 0;

    if (light < 25) lamp_level = 0;
    else if (light < 50) lamp_level = 1;
    else if (light < 75) lamp_level = 2;
    else lamp_level = 3;

    /* ---- OCPP protected LED update ---- */
    if (ocpp_acquire(self, LAMP_CEILING)) {
      update_lamp_leds(lamp_level);
      ocpp_release(self, LAMP_CEILING);
    } else {
      /* fallback if not permitted */
      update_lamp_leds(lamp_level);
    }
    /* ----------------------------------- */

    idx = log_put % MSGBOX_SIZE;
    sprintf(log_pool[idx], "Light:%u Lamp:%d", light, lamp_on);
    if (os_mbx_send(&msgbox, (void*)log_pool[idx], 40) == OS_R_OK)
      log_put++;

    os_evt_set(EVT_LIGHT_UPDATE, t_display);
    os_dly_wait(150);
  }
}

/* ---------------- Display Task ---------------- */
__task void display_task(void) {
  char line[40];
  unsigned int t, l;
  unsigned char fan, lamp;

  for (;;) {
    os_evt_wait_or(EVT_TEMP_UPDATE | EVT_LIGHT_UPDATE, 200);
    if (os_sem_wait(&sem_sensors, 50) == OS_R_OK) {
      t = sensor_temp; l = sensor_light;
      os_sem_send(&sem_sensors);
    }
    fan = fan_on;
    lamp = lamp_on;

    if (os_mut_wait(&mut_lcd, 100) == OS_R_OK) {
      LCD_cls();
      sprintf(line, "T:%dC L:%u", t, l);
      LCD_puts((U8*)line);
      LCD_gotoxy(1,2);
      sprintf(line, "Fan:%d Lamp:%d", fan, lamp);
      LCD_puts((U8*)line);
      os_mut_release(&mut_lcd);
    }

    FIO2SET = LED_STATUS; os_dly_wait(10);
    FIO2CLR = LED_STATUS;
  }
}

/* ---------------- Logger Task ---------------- */
__task void logger_task(void) {
  void *msg;
  for (;;) {
    if (os_mbx_wait(&msgbox, &msg, 200) == OS_R_OK) {
      if (os_mut_wait(&mut_lcd, 100) == OS_R_OK) {
        LCD_gotoxy(1,2);
        LCD_puts((U8*)"Log:");
        LCD_puts((U8*)msg);
        os_mut_release(&mut_lcd);
      }
    } else os_dly_wait(50);
  }
}

/* ---------------- Init Task ---------------- */
__task void init(void) {
  FIO2DIR = 0xFF;
  FIO2CLR = 0xFF;
  PINSEL10 = 0;

  os_sem_init(&sem_sensors, 1);
  os_mut_init(&mut_lcd);
  os_mut_init(&mut_ceiling);
  os_mbx_init(&msgbox, MSGBOX_SIZE);

  LCD_init();
  LCD_cur_off();
  LCD_cls();
  LCD_puts((U8*)"Desk Fan + Lamp (ICPP/OCPP)");

  /* create and register tasks */
  t_temp    = os_tsk_create(temp_task, 3); register_task(t_temp, 3);
  t_light   = os_tsk_create(light_task, 4); register_task(t_light, 4);
  t_display = os_tsk_create(display_task, 5); register_task(t_display, 5);
  t_logger  = os_tsk_create(logger_task, 6); register_task(t_logger, 6);

  os_tsk_delete_self();
}

/* ---------------- Main ---------------- */
int main(void) {
  os_sys_init(init);
}
