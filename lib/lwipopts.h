#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H
// ============================================================================
// lwipopts.h -- Configuração da pilha TCP/IP lwIP (Wi-Fi da Pico 2 W + MQTT)
// O Pico SDK procura este arquivo pelo nome exato "lwipopts.h" (minúsculo).
// ============================================================================

// 1. Sistema (bare-metal, sem RTOS)
#define NO_SYS                      1
#define LWIP_SOCKET                 0
#define LWIP_COMPAT_SOCKETS         0
#define LWIP_NETCONN                0

// 2. Memória
#define LWIP_NETIF_TX_SINGLE_PBUF   1
#define LWIP_NETIF_RX_SINGLE_PBUF   1
#define MEM_SIZE                    8192
#define MEM_ALIGNMENT               4
#define PBUF_POOL_SIZE              24

// 3. Protocolos
#define LWIP_IPV4                   1
#define LWIP_ARP                    1
#define LWIP_TCP                    1
#define LWIP_UDP                    1
#define LWIP_DHCP                   1   // a Pico recebe IP do roteador
#define LWIP_ICMP                   1
#define LWIP_DNS                    0   // broker endereçado por IP
#define LWIP_IGMP                   0
#define LWIP_NETIF_HOSTNAME         1

// 4. TCP
#define LWIP_TCP_KEEPALIVE          1
#define TCP_MSS                     1460
#define TCP_WND                     (8 * TCP_MSS)
#define TCP_SND_BUF                 (8 * TCP_MSS)
#define TCP_SND_QUEUELEN            ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define MEMP_NUM_TCP_SEG            32

// 5. Cliente MQTT do lwIP (lwip/apps/mqtt.h)
#define MEMP_NUM_SYS_TIMEOUT        (LWIP_NUM_SYS_TIMEOUT_INTERNAL + 1)  // timer do keep-alive
#define MQTT_OUTPUT_RINGBUF_SIZE    1024   // telemetria JSON de ~150 bytes
#define MQTT_VAR_HEADER_BUFFER_LEN  256    // tópico + conteúdo dos comandos recebidos
#define MQTT_REQ_MAX_IN_FLIGHT      8
#define MQTT_CONNECT_TIMOUT         5      // desiste de um CONNECT sem resposta após 5 s

#endif /* _LWIPOPTS_H */
