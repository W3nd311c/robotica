def beep():
    for i in range(5):
        ev3.speaker.beep()
        ev3.screen.draw_text(50, 50, "BIPE")
        wait(1000)
