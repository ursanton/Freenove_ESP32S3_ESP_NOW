#ifndef WIFI_SECRETS_H
#define WIFI_SECRETS_H

/*
  Beispiel fuer private WLAN-Zugangsdaten
  ---------------------------------------
  Diese Datei ist nur eine Vorlage. Fuer den echten Betrieb wird
  wifi_secrets.h verwendet. Dort stehen SSID und Passwort des Routers.

  Wichtig: wifi_secrets.h sollte nicht veroeffentlicht oder geteilt werden,
  weil darin echte Zugangsdaten stehen koennen.

  Wenn das WLAN nicht erreichbar ist, startet das Projekt automatisch den
  Access Point aus board_config.h.
*/

const char *WIFI_SSID = "your_wifi_name";
const char *WIFI_PASSWORD = "your_wifi_password";

#endif  // WIFI_SECRETS_H
