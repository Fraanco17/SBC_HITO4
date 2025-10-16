# See the build system documentation in IDF programming guide
# for more information about component CMakeLists.txt files.

idf_component_register(
    SRCS "main.c" "bme680_port.c" "bme68x/bme68x.c"      # list the source files of this component
    INCLUDE_DIRS   "." "bme68x"    # optional, add here public include directories
    PRIV_INCLUDE_DIRS   # optional, add here private include directories
    REQUIRES      
    		esp_wifi 
    		esp_netif 
    		esp_event 
    		nvs_flash 
    		esp_http_server 
    		esp_http_client
    		esp_timer
    		driver
    		esp_adc
			mqtt
    PRIV_REQUIRES       # optional, list the private requirements
)
