def led_vermelho():
    ev3.light.on(Color.RED)
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "VERMELHO")

def led_verde():
    ev3.light.on(Color.GREEN)
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "VERDE")

def led_desligado():
    ev3.light.off()
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "DESLIGADO")

ev3.screen.clear()
