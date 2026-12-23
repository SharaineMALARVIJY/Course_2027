# Connection au routeur Wifi

## Connection

    Wifi:
    NitROS ou NitROS_5G
    GQmFV3Uc

    Voiture1 :
    sorbonne (host name, user, password)

    Voiture 2 :
    sorbonne2 (host name, user, password)


## Pour modifier

    sudo nano /etc/netplan/*.yaml

Exemple :

    network:
      version: 2
      wifis:
        wlan0:
          regulatory-domain: "FR"
          optional: true
          dhcp4: true
          access-points:
            "NitROS":
              password: "GQmFV3Uc"
              auth:
                key-management: "psk"

Edite, puis Ctrl + O, Entrée, puis Ctrl + X
Applique : 

    sudo netplan apply
    sudo systemctl restart netplan-wpa-wlan0.service
