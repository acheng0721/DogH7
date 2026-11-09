#ifndef MOTOR_NETWORK_CONFIG_H
#define MOTOR_NETWORK_CONFIG_H

/* PC Ethernet adapter: 192.168.10.100 / 255.255.255.0. No gateway is needed. */
#define MOTOR_NET_MAC               {0x02U, 0x44U, 0x4FU, 0x47U, 0x48U, 0x37U}
#define MOTOR_NET_IP                {192U, 168U, 10U, 50U}
#define MOTOR_NET_SUBNET            {255U, 255U, 255U, 0U}
#define MOTOR_NET_GATEWAY           {0U, 0U, 0U, 0U}
#define MOTOR_NET_PORT              (5000U)
#define MOTOR_NET_VELOCITY_TIMEOUT_MS (500U)
/* Target feedback rate matches the existing 5 ms CAN control period. */
#define MOTOR_NET_FEEDBACK_PERIOD_MS (5U)
/* Bound RX work so queued traffic cannot starve the CAN scheduler. */
#define MOTOR_NET_RX_PACKETS_PER_POLL (8U)
#define MOTOR_NET_RX_BUDGET_MS        (1U)

#endif
