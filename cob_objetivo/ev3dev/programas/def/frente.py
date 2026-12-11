def mover_frente(rot=360, v=frente):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)
