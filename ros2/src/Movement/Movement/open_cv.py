import cv2 as cv
import numpy as np

HSV_MIN = np.array([35, 160, 150], dtype=np.uint8)
HSV_MAX = np.array([65, 255, 255], dtype=np.uint8)

DIAMETRO_MINIMO = 16  # Pixels na imagem da câmera
DIAMETRO_MAXIMO_RELATIVO = 0.35  # Fração do menor lado do quadro
CIRCULARIDADE_MINIMA = 0.65
PROPORCAO_MINIMA = 0.72
VERDE_MAXIMO_AO_REDOR = 0.20
FRAMES_CONFIRMA = 5  # Frames seguidos para confirmar (use 1 para fechar no mesmo instante)

KERNEL = cv.getStructuringElement(cv.MORPH_ELLIPSE, (3, 3))


def detectar_lampada(mask):
    altura, largura = mask.shape
    diametro_maximo = DIAMETRO_MAXIMO_RELATIVO * min(altura, largura)

    contornos, _ = cv.findContours(
        mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE
    )

    melhor_caixa = None
    melhor_circularidade = 0.0

    for contorno in contornos:
        x, y, w, h = cv.boundingRect(contorno)
        diametro = max(w, h)

        if not DIAMETRO_MINIMO <= diametro <= diametro_maximo:
            continue

        if min(w, h) / diametro < PROPORCAO_MINIMA:
            continue

        area = cv.contourArea(contorno)
        perimetro = cv.arcLength(contorno, True)
        if perimetro == 0:
            continue

        circularidade = 4 * np.pi * area / perimetro**2
        if circularidade < CIRCULARIDADE_MINIMA:
            continue

        # Mede o verde numa faixa ao redor do contorno.
        margem = max(2, round(0.12 * diametro))
        x1, y1 = x - margem, y - margem
        x2, y2 = x + w + margem, y + h + margem

        # Exige que todo o entorno esteja visível na imagem.
        if x1 < 0 or y1 < 0 or x2 > largura or y2 > altura:
            continue

        recorte = mask[y1:y2, x1:x2]
        silhueta = np.zeros_like(recorte)
        deslocamento = np.array([[[x1, y1]]], dtype=np.int32)
        cv.drawContours(silhueta, [contorno - deslocamento], -1, 255, cv.FILLED)

        kernel_entorno = cv.getStructuringElement(
            cv.MORPH_ELLIPSE, (2 * margem + 1, 2 * margem + 1)
        )
        entorno = cv.subtract(cv.dilate(silhueta, kernel_entorno), silhueta)
        pixels_entorno = cv.countNonZero(entorno)
        pixels_verdes = cv.countNonZero(cv.bitwise_and(recorte, entorno))

        if pixels_entorno == 0:
            continue

        if pixels_verdes / pixels_entorno > VERDE_MAXIMO_AO_REDOR:
            continue

        if circularidade > melhor_circularidade:
            melhor_caixa = (x, y, w, h)
            melhor_circularidade = circularidade

    return melhor_caixa


def le_cor(cap, contador):
    """Processa um frame. Retorna (verde_confirmado, novo_contador)."""
    ret, frame = cap.read()
    if not ret:
        return False, 0

    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
    mask = cv.inRange(hsv, HSV_MIN, HSV_MAX)
    mask = cv.morphologyEx(mask, cv.MORPH_OPEN, KERNEL)
    mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, KERNEL)

    caixa = detectar_lampada(mask)
    contador = contador + 1 if caixa is not None else 0

    if caixa is not None:
        x, y, w, h = caixa
        cv.rectangle(frame, (x, y), (x + w - 1, y + h - 1), (0, 255, 255), 2)

    cv.putText(
        frame, f"Buscando semaforo ({contador}/{FRAMES_CONFIRMA})", (12, 30),
        cv.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2
    )
    cv.imshow("Frame", frame)
    cv.waitKey(1)

    return contador >= FRAMES_CONFIRMA, contador


def semaforo(camera_index=0):
    cap = cv.VideoCapture(camera_index)
    contador = 0

    try:
        while True:
            verde, contador = le_cor(cap, contador)
            if verde:
                break
    finally:
        # Libera a câmera e fecha a janela
        cap.release()
        cv.destroyAllWindows()