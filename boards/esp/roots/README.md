# Public roots for the MQTT broker

The roots the firmware trusts for a broker set with `MqttTrust::PublicRoots` (the contracts' `docs/mqtt-relay.md`, "Public roots", and `[mqtt.broker_settings] public_roots` in `transport.toml`). They are compiled into flash in DER and parsed one at a time, only when a broker's chain names one of them as its issuer.

Taken from Mozilla's CA bundle (Python `certifi`). SHA-256 of each file:

| File | Root | SHA-256 |
| --- | --- | --- |
| `isrg-root-x1.der` | ISRG Root X1 (Let's Encrypt) | `96bcec06264976f37460779acf28c5a7cfe8a3c0aae11a8ffcee05c0bddf08c6` |
| `isrg-root-x2.der` | ISRG Root X2 (Let's Encrypt) | `69729b8e15a86efc177a57afb7171dfc64add28c2fca8cf1507e34453ccb1470` |
| `gts-root-r1.der` | GTS Root R1 (Google Trust Services) | `d947432abde7b7fa90fc2e6b59101b1280e0e1c7e4e40fa3c6887fff57a7f4cf` |
| `gts-root-r4.der` | GTS Root R4 (Google Trust Services) | `349dfa4058c5e263123b398ae795573c4e1313c83fe68f93556cd5e8031b3c7d` |
| `amazon-root-ca-1.der` | Amazon Root CA 1 | `8ecde6884f3d87b1125ba31ac3fcb13d7016de7f57cc904fe1cb97c6ae98196e` |
| `digicert-global-root-g2.der` | DigiCert Global Root G2 | `cb3ccbb76031e5e0138f8dd39a23f9de47ffc35e43c1144cea27d46a5ab1cb5f` |
| `usertrust-rsa.der` | USERTrust RSA Certification Authority (Sectigo, ZeroSSL) | `e793c9b02fd8aa13e21c31228accb08119643b749c898964b1746d46c3d4cbd2` |

To add a root, add its DER here and to `PUBLIC_ROOTS` in `src/network.rs`. Check its fingerprint against the authority's own page.
