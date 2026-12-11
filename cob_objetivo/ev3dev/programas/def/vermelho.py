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

            mover_frente(rot=30)
            wait(150)
            mover_tras(rot=30)
            wait(150)

        contagem_vermelho += 1
        ev3.light.on(Color.RED)
        ev3.speaker.beep(frequency=440, duration=500)
        return True
    return False
