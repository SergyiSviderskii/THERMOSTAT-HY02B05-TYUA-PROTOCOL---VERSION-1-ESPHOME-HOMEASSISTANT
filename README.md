# THERMOSTAT HY02B05 — Tuya Protocol v1 (ESPHome / Home Assistant)

Custom ESPHome component and configuration for the **HY02B05** thermostat (based on the **TYWE3S** / ESP8266 module) operating on **Tuya MCU Protocol v1**.

### Why a custom component?
Standard ESPHome `tuya` components are designed for Tuya Protocol v3 (and v2), which has slight differences from **Protocol v1** that prevent full control over this thermostat. This custom implementation is based on the `esphome-tuya` architecture, adapted specifically for Protocol v1, and exposes the complete functionality of the device.

> *Note: This project was created without formal programming experience, so the code structure is kept practical and straightforward. It is tested and running reliably on 6 thermostats.*

---

### Repository Structure
* `thermostat-electric-heating.yaml` — main ESPHome device configuration file.
* `secrets.yaml` — example secrets file (Wi-Fi credentials, API keys, etc.).
* `device/` — device-specific configuration files.
* `components/my_components/tuya_uart/thermostats/tuya/` — custom C++ component files for Tuya Protocol v1.
* `lovelace_thermostat.yaml` — complete Home Assistant Lovelace dashboard card configuration.
* `foto/` — hardware photos and flashing pinout references.
---

### Installation & Flashing Guide

1. **Connect the ESP (TYWE3S) to your USB-UART programmer:**
   * You do not need to unsolder the ESP module from the board.
   * Place a jumper between `RESET` and `GND` on connector `JP1` (see reference photos in the `foto/` folder) to keep the MCU in reset while flashing.
   * *Recommended:* Back up the original factory firmware first using `esptool`.
   *     TYWE3S    ->  USB-UART (3.3V)
   *     VCC (3.3V) ->  3V3
   *     GND        ->  GND
   *     TX (TXD0)  ->  RX
   *      RX (RXD0)  ->  TX
   *     GPIO0      ->  GND (close the circuit when power is applied, then open it after 2–3 seconds)

2. **Copy project files to Home Assistant:**
   * Copy the `components/` folder, `device/` folder, `thermostat-electric-heating.yaml`, and `secrets.yaml` to your `/config/esphome/` directory.

3. **Configure device credentials:**
   * Open the ESPHome add-on in Home Assistant and create a new ESP8266 device (or copy the generated API encryption key and OTA password into your configuration).
   * The encryption setting is commented out in the configuration file, but the over-the-air ('password ota') firmware update setting is not. 
   * If you do not want to use it, you must also comment out the OTA update option in the configuration file.
   * You can also change the name "thermostat" itself along the way: device/common/function/thermostats/hy02b05_version_1.yaml
   * But it is better to follow the new Home Assistant standard: device location, device name, and entity function.
   * To do this, you simply need to change the device's location in the header file (installation_area: "....").
   * All of this can be changed within Home Assistant, as the task of determining location falls under the jurisdiction of the Home System.
   * I won’t go into detail about customization in Home Assistant, as that would be unnecessary.

4. **Compile and flash:**
   * Compile the firmware in ESPHome and flash it to the TYWE3S module.
   * Disconnect the programmer, remove the `RESET–GND` jumper, and power on the thermostat.
---
> **OTA Password Note:** To ensure over-the-air (OTA) updates work properly, note that the OTA password setting (`password_ota`) is enabled (uncommented) by default in the configuration file. If you prefer not to use it, simply comment it out. I keep this feature active as a useful carryover from earlier ESPHome versions—it provides an extra layer of safety to prevent accidentally flashing the wrong firmware when managing multiple identical devices in the same home.

### Lovelace Dashboard (`lovelace_thermostat.yaml`)

The included `lovelace_thermostat.yaml` file contains a complete dashboard configuration that supports the **full functionality of the thermostat**, utilizing **all entities** exposed by this custom firmware. 

To use it, copy the YAML into a new manual card in Home Assistant and replace `"dom_termostat"` with your thermostat's device name.


### Alternative: Remote Installation via GitHub Packages (No Manual File Copying)

Instead of manually copying folders to `/config/esphome/`, you can pull the configuration and custom component directly from this GitHub repository. 

Create a new device in ESPHome, make sure all required keys from `secrets.yaml` are added to your local `/config/esphome/secrets.yaml`, and paste the following configuration:

```yaml
# HY02B05 TYUA (tywe3s)) PROTOCOL VERSION 1

# Simply omitting a value in the firmware’s "password_ota" (configuration/metadata) does not
# eliminate the empty value—even empty quotation marks still act as a "passport" entry.
# To get rid of it completely, you need to comment it out in the code itself.  
substitutions:
  hostname: "thermostat-electric-heating"                       # device name 
  #key_api: ""  
  password_ota: ""                                              # set the device profile via an over-the-air (OTA) firmware update
  installation_area: "dom -..."                                 # location zone
  # Replace with your actual climate entity_id
  #  This device name is required so that values  within the 
  #  Home System Lovelace interface can change without the 
  #  interface itself needing to be reloaded. 
  #  (In particular, this was done to record the maximum and 
  #  minimum temperatures following a change.)
  reload_config: "climate.dom_termostat"                         # Replace with your actual climate entity_id

packages:
  thermostat_base:
    url: https://github.com/SergyiSviderskii/esphome-tuya-thermostats-hy02b05
    ref: main
    files:
      - device/thermostats/general.yaml
      - device/common/function/thermostats/hy02b05_version_1.yaml
    refresh: 1d # Use 'never' to lock the version, or '1d' to check for updates daily
```

