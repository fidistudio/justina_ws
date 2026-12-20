# What Listen is doing, published on /hri/listen/state (transient_local).
# The screen and the logger read it.
uint8 IDLE=0
uint8 LISTEN_PREPARING=1
uint8 LISTEN_READY=2
uint8 HEARING=3
uint8 TRANSCRIBING=4

uint8 state
