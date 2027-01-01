from interface import usb_interface

iface = usb_interface()
iface.loadMotor(0, segments=[(400, -1), (3600, 0)])
iface.enableMotor(0)
iface.startMove()
print(iface.awaitMoveEnd())
iface.disableMotor(0)