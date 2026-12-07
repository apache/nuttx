==================
PHY Device Drivers
==================

These drivers use the :doc:`PHYLIB framework </os/networking/phylib>`.

Realtek RTL8201F and RTL8211F
=============================

``CONFIG_NET_PHY_REALTEK_RTL8201F`` enables the Clause 22 MII/RMII driver;
``CONFIG_NET_PHY_REALTEK_RTL8211F`` enables the RTL8211F-VD and RTL8211F/FDI
RGMII driver. The enabled PHY drivers are registered automatically by
``phy_initialize()`` during driver initialization, so board/MAC code does
not need to register them before creating PHY devices.

Set ``phydev->interface`` before ``phy_connect()``. For RTL8201F, select
``PHY_INTERFACE_RMII`` when the reference clock is supplied to the PHY,
or ``PHY_INTERFACE_RMII_PHY_CLK_OUT`` when the PHY supplies the clock.
The interface mode determines clock direction in both the MAC and PHY
drivers; no separate clock flag or driver-private configuration is needed.
The RTL8201F driver preserves RMII timing and oscillator settings.
RTL8211F programs both delay
bits according to ``PHY_INTERFACE_RGMII``, ``RGMII_ID``, ``RGMII_TXID`` or
``RGMII_RXID`` (no internal delay, both, TX only or RX only). Both drivers
use generic Clause 22 capability discovery, auto-negotiation, negotiated
link-status resolution and power control. Register-page operations are
serialized by the PHYLIB paged-access helpers. These drivers use polling
and auto-negotiation; forced link modes and PHY interrupts are not
implemented.

Microchip KSZ9131
=================

``CONFIG_NET_PHY_MICROCHIP_KSZ9131`` enables the KSZ9131 10/100/1000 RGMII
driver. It reaches the MMD2 registers through the Clause 22 MMD access
registers, so the MDIO bus needs no Clause 45 support. The driver is
registered automatically by ``phy_initialize()`` during driver
initialization.

Set ``phydev->interface`` to one of ``PHY_INTERFACE_RGMII``, ``RGMII_ID``,
``RGMII_TXID`` or ``RGMII_RXID`` before ``phy_connect()``; other modes
return ``-EOPNOTSUPP``. Board data (RXC/TXC pad skew in 100 ps steps,
zero data-pad skew, maximum advertised speed) is described by
``struct ksz9131_config_s`` and passed with ``ksz9131_set_config()`` after
``phy_device_create()`` and before ``phy_connect()``. ``config_init``
resets the PHY, programs the skews, enables the RXC/TXC delay DLLs and
trims the advertised speed. Without a configuration the skews keep their
power-on values. Auto-negotiation, link status and power control use the
generic Clause 22 helpers. The driver uses polling; PHY interrupts are not
implemented.
