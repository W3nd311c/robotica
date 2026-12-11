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

def beep():
    for i in range(5):
        ev3.speaker.beep()
        ev3.screen.draw_text(50, 50, "BIPE")
        wait(1000)

def parar():
    if MA and MB:
        MA.stop()
        MB.stop()

def mover_frente(rot=360, v=frente):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)

def mover_tras(rot=360, v=tras):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)

def giro_90_direita():
    if MA and MB:
        MA.run_angle(tras, ROT_90, wait=False)
        MB.run_angle(frente, ROT_90, wait=True)

def giro_90_esquerda():
    if MA and MB:
        MA.run_angle(frente, ROT_90, wait=False)
        MB.run_angle(tras, ROT_90, wait=True)

def giro_180():
    if MA and MB:
        MA.run_angle(frente, ROT_180, wait=False)
        MB.run_angle(tras, ROT_180, wait=True)

def asas_abertas():
    if MC and MD:
        MC.run_angle(-90, 90, wait=False)
        MD.run_angle(90, 90, wait=True)
        ev3.screen.draw_text(0, 40, "ASAS_ABERTAS")    

def asas_fechadas():
    if MC and MD:
        MC.run_angle(90, 90, wait=False)
        MD.run_angle(-90, 90, wait=True)
        ev3.screen.draw_text(0, 30, "ASAS_FECHADAS")     

def vermelho():
    global contagem_vermelho
    if S1 and S2 and S1.color() == Color.RED and S2.color() == Color.RED:
        ev3.light.on(Color.RED)
        
        for i in range(total_checagens):
            ev3.screen.clear()
            ev3.screen.draw_text(0, 0, "S1: " + str(S1.color()))
            ev3.screen.draw_text(0, 20, "S2: " + str(S2.color()))
            ev3.screen.draw_text(0, 65, "CHECAGEM: " + str(i + 1) + "/" + str(total_checagens))
            wait(100)

            if S1.color() != Color.RED or S2.color() != Color.RED:
                ev3.light.on(Color.GREEN)
                return False

            mover_tras()
            wait(150)
            mover_frente()
            wait(150)

        contagem_vermelho += 1
        ev3.light.on(Color.RED)
        ev3.speaker.beep(frequency=440, duration=500)
        return True
    return False
