import struct
from PIL import Image, ImageSequence, ImageOps

INPUT_GIF = "cat.gif"        # Путь к исходному GIF любого разрешения
OUTPUT_BIN = "cat256x192.bin"   # Выходной raw-файл для записи на SD

# Целевое разрешение матрицы (X * Y)
X = 256
Y = 192

BG_COLOR = (0, 0, 0)           # Цвет фона (чёрный для LED-матрицы)
FIT_MODE = "cover"           # Режим подгонки:
                               # "contain" - вписать с сохранением пропорций (добавятся чёрные полосы)
                               # "cover"   - заполнить экран с обрезкой краёв (без искажений)
                               # "stretch" - растянуть ровно на X*Y (может исказить пропорции)

def rgb888_to_rgb565(r: int, g: int, b: int) -> int:
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)

def fit_frame(img: Image.Image, target_w: int, target_h: int, mode: str, bg_color: tuple) -> Image.Image:
    if img.size == (target_w, target_h):
        return img

    if mode == "stretch":
        return img.resize((target_w, target_h), Image.Resampling.LANCZOS)
    elif mode == "cover":
        return ImageOps.fit(img, (target_w, target_h), method=Image.Resampling.LANCZOS)
    else:  # "contain" (по умолчанию)
        return ImageOps.pad(img, (target_w, target_h), method=Image.Resampling.LANCZOS, color=bg_color + (255,))

def convert_gif_to_raw(gif_path: str, bin_path: str, width: int, height: int):
    img = Image.open(gif_path)
    frame_count = 0
    bytes_per_frame = width * height * 2

    # Проверка кратности размеру сектора SD-карты (512 байт)
    if bytes_per_frame % 512 != 0:
        print(f"Внимание: размер кадра ({bytes_per_frame} байт) не кратен 512 байтам (сектору SD)!")

    # Холст для корректной склейки оптимизированных GIF (disposal methods)
    canvas = Image.new("RGBA", img.size, BG_COLOR + (255,))

    with open(bin_path, "wb") as f:
        for frame in ImageSequence.Iterator(img):
            # Накладываем текущий кадр поверх предыдущего состояния холста
            rgba = frame.convert("RGBA")
            canvas = Image.alpha_composite(canvas, rgba)

            # Масштабируем до целевого разрешения X * Y
            resized = fit_frame(canvas, width, height, FIT_MODE, BG_COLOR)

            # Композитинг на сплошной фон и перевод в RGB
            bg = Image.new("RGBA", (width, height), BG_COLOR + (255,))
            composited = Image.alpha_composite(bg, resized).convert("RGB")

            # Упаковка в 16-бит RGB565 Little-Endian (<H)
            pixels = list(composited.getdata())
            raw_bytes = bytearray(bytes_per_frame)
            for i, (r, g, b) in enumerate(pixels):
                struct.pack_into("<H", raw_bytes, i * 2, rgb888_to_rgb565(r, g, b))

            f.write(raw_bytes)
            frame_count += 1

    total_bytes = frame_count * bytes_per_frame
    total_sectors = total_bytes // 512
    sectors_per_frame = bytes_per_frame // 512

    print(f"Готово! Исходный размер: {img.size[0]}x{img.size[1]} -> Целевой: {width}x{height}")
    print(f"Кадров: {frame_count} (укажите .TOTAL_FRAMES({frame_count}) в Verilog)")
    print(f"Размер файла: {total_bytes} байт ({total_sectors} секторов)")
    print(f"Секторов на 1 кадр: {sectors_per_frame}")

if __name__ == "__main__":
    convert_gif_to_raw(INPUT_GIF, OUTPUT_BIN, X, Y)