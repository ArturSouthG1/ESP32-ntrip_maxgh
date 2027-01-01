idf_component_register(SRCS "main.c"
		"config.c"
		"core_dump.c"
		"cpu_temp.c"
		"gnss_stats.c"
		"log.c"
		"interface/ntrip_util.c"
		"retry.c"
		"status_led.c"
		"stream_stats.c"
		"telegram_alert.c"
		"uart.c"
		"util.c"
		"web_server.c"
		"wifi.c"
		"interface/ntrip_server.c"
		"interface/ntrip_server_2.c"

		"protocol/nmea.c"
        INCLUDE_DIRS "include"
		REQUIRES esp_netif app_update spi_flash driver esp_wifi nvs_flash espcoredump tcp_transport esp_http_server esp_http_client mbedtls json vfs spiffs lwip button
		EMBED_TXTFILES "telegram_ca.pem")

spiffs_create_partition_image(www ../www FLASH_IN_PROJECT)
