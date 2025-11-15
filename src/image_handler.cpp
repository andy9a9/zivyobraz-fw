#include "image_handler.h"

#include "display.h"
#include "state_manager.h"

#ifdef TYPE_BW
  #include <GxEPD2_BW.h>
#elif defined TYPE_3C
  #include <GxEPD2_3C.h>
#elif defined TYPE_4C
  #include <GxEPD2_4C.h>
#elif defined TYPE_GRAYSCALE
  #include "GxEPD2_4G_4G.h"
  #include "GxEPD2_4G_BW.h"
#elif defined TYPE_7C
  #include <GxEPD2_7C.h>
#endif

namespace ImageHandler
{

// Helper to print error when reading fails
static void printReadError(uint32_t bytesRead)
{
  Serial.print("Client got disconnected after bytes: ");
  Serial.println(bytesRead);
}

void readImageData(HttpClient& http)
{
  // Let's read bitmap
  static const uint16_t input_buffer_pixels = 800; // may affect performance
  static const uint16_t max_row_width = 1872;      // for up to 7.8" display 1872x1404
  static const uint16_t max_palette_pixels = 256;  // for depth <= 8

  int16_t x = Display::getWidth() - Display::getResolutionX();
  int16_t y = Display::getHeight() - Display::getResolutionY();

  uint8_t input_buffer[3 * input_buffer_pixels];        // up to depth 24
  uint8_t output_row_mono_buffer[max_row_width / 8];    // buffer for at least one row of b/w bits
  uint8_t output_row_color_buffer[max_row_width / 8];   // buffer for at least one row of color bits
  uint8_t mono_palette_buffer[max_palette_pixels / 8];  // palette buffer for depth <= 8 b/w
  uint8_t color_palette_buffer[max_palette_pixels / 8]; // palette buffer for depth <= 8 c/w
  uint16_t rgb_palette_buffer[max_palette_pixels];      // palette buffer for depth <= 8 for buffered graphics, needed for 7-color display

  // Defaults - also for BW
  bool with_color = false;
  bool has_multicolors = false;
  bool grayscale = false;

#ifdef TYPE_GRAYSCALE
  with_color = true;
  has_multicolors = false;
  grayscale = true;

#elif defined TYPE_3C
  with_color = true;
  has_multicolors = false;
  grayscale = false;

#elif (defined TYPE_4C) || (defined TYPE_7C)
  with_color = true;
  has_multicolors = true;
  grayscale = false;
#endif

  bool valid = false; // valid format to be handled
  bool flip = true;   // bitmap is stored bottom-to-top

  uint32_t startTime = millis();

  // Validate bounds
  if ((x >= Display::getWidth()) || (y >= Display::getHeight()))
  {
    return;
  }

  // Read format header (2 bytes)
  uint16_t header = http.read16();
  Serial.print("Header: 0x");
  Serial.println(header, HEX);

  if (header == 0x4D42)
  { // BMP signature
    uint32_t fileSize = http.read32();
    uint32_t creatorBytes = http.read32();
    (void)creatorBytes;                   // unused
    uint32_t imageOffset = http.read32(); // Start of image data
    uint32_t headerSize = http.read32();
    uint32_t width = http.read32();
    int32_t height = (int32_t)http.read32();
    uint16_t planes = http.read16();
    uint16_t depth = http.read16(); // bits per pixel
    uint32_t format = http.read32();
    uint32_t bytes_read = 7 * 4 + 3 * 2; // read so far

    if ((planes == 1) && ((format == 0) || (format == 3)))
    { // uncompressed is handled, 565 also
      Serial.print("File size: ");
      Serial.println(fileSize);
      Serial.print("Image Offset: ");
      Serial.println(imageOffset);
      Serial.print("Header size: ");
      Serial.println(headerSize);
      Serial.print("Bit Depth: ");
      Serial.println(depth);
      Serial.print("Image size: ");
      Serial.print(width);
      Serial.print('x');
      Serial.println(height);

      // BMP rows are padded (if needed) to 4-byte boundary
      uint32_t rowSize = (width * depth / 8 + 3) & ~3;
      if (depth < 8) rowSize = ((width * depth + 8 - depth) / 8 + 3) & ~3;
      if (height < 0)
      {
        height = -height;
        flip = false;
      }
      uint16_t w = width;
      uint16_t h = height;
      if ((x + w - 1) >= Display::getWidth()) w = Display::getWidth() - x;
      if ((y + h - 1) >= Display::getHeight()) h = Display::getHeight() - y;

      // if (w <= max_row_width) // handle with direct drawing
      {
        valid = true;
        uint8_t bitmask = 0xFF;
        uint8_t bitshift = 8 - depth;
        uint16_t red, green, blue;
        bool whitish = false;
        bool lightgrey = false;
        bool darkgrey = false;
        bool colored = false;

        if (depth == 1) with_color = false;
        if (depth <= 8)
        {
          if (depth < 8) bitmask >>= depth;
          // bytes_read += http.skip(54 - bytes_read); //palette is always @ 54
          bytes_read += http.skip((int32_t)(imageOffset - (4 << depth) - bytes_read)); // 54 for regular, diff for colorsimportant

          for (uint16_t pn = 0; pn < (1 << depth); pn++)
          {
            blue = http.readByte();
            green = http.readByte();
            red = http.readByte();
            http.skip(1);
            bytes_read += 4;
            whitish = with_color ? ((red > 0x80) && (green > 0x80) && (blue > 0x80)) : ((red + green + blue) > 3 * 0x80); // whitish
            colored = (red > 0xF0) || ((green > 0xF0) && (blue > 0xF0));                                                  // reddish or yellowish?
            if (0 == pn % 8)
            {
              mono_palette_buffer[pn / 8] = 0;
              color_palette_buffer[pn / 8] = 0;
            }
            mono_palette_buffer[pn / 8] |= whitish << pn % 8;
            color_palette_buffer[pn / 8] |= colored << pn % 8;
            // Serial.print("0x00"); Serial.print(red, HEX); Serial.print(green, HEX); Serial.print(blue, HEX);
            // Serial.print(" : "); Serial.print(whitish); Serial.print(", "); Serial.println(colored);
            rgb_palette_buffer[pn] = ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | ((blue & 0xF8) >> 3);
          }
        }

        uint32_t rowPosition = flip ? imageOffset + (height - h) * rowSize : imageOffset;
        // Serial.print("skip "); Serial.println(rowPosition - bytes_read);
        bytes_read += http.skip((int32_t)(rowPosition - bytes_read));

        for (uint16_t row = 0; row < h; row++, rowPosition += rowSize)
        { // for each line
          if (!http.isConnected()) break;
          delay(1); // yield() to avoid WDT
          uint32_t in_remain = rowSize;
          uint32_t in_idx = 0;
          uint32_t in_bytes = 0;
          uint8_t in_byte = 0; // for depth <= 8
          uint8_t in_bits = 0; // for depth <= 8
          uint16_t color = GxEPD_WHITE;

          for (uint16_t col = 0; col < w; col++)
          { // for each pixel
            yield();
            if (!http.isConnected()) break;

            // Time to read more pixel data?
            if (in_idx >= in_bytes)
            { // ok, exact match for 24bit also (size IS multiple of 3)
              uint32_t get = min(in_remain, (uint32_t)sizeof(input_buffer));
              uint32_t got = http.readBytes(input_buffer, (int32_t)get);
              while ((got < get) && http.isConnected())
              {
                // Serial.print("got "); Serial.print(got); Serial.print(" < "); Serial.print(get); Serial.print(" @ "); Serial.println(bytes_read);
                uint32_t gotmore = http.readBytes(input_buffer + got, (int32_t)(get - got));
                got += gotmore;
                if (gotmore == 0) break;
              }
              in_bytes = got;
              in_remain -= got;
              bytes_read += got;
            }

            if (!http.isConnected())
            {
              Serial.print("Error: got no more after ");
              Serial.print(bytes_read);
              Serial.println(" bytes read!");
              break;
            }

            whitish = false;
            lightgrey = false;
            darkgrey = false;
            colored = false;

            switch (depth)
            {
              case 32:
              case 24:
                blue = input_buffer[in_idx++];
                green = input_buffer[in_idx++];
                red = input_buffer[in_idx++];
                if (depth == 32) in_idx++;                                                                                      // skip alpha
                whitish = with_color ? ((red > 0x80) && (green > 0x80) && (blue > 0x80)) : ((red + green + blue) > 3 * 0x80);   // whitish
                lightgrey = with_color ? ((red > 0x60) && (green > 0x60) && (blue > 0x60)) : ((red + green + blue) > 3 * 0x60); // lightgrey
                darkgrey = with_color ? ((red > 0x40) && (green > 0x40) && (blue > 0x40)) : ((red + green + blue) > 3 * 0x40);  // darkgrey
                colored = (red > 0xF0) || ((green > 0xF0) && (blue > 0xF0));                                                    // reddish or yellowish?
                color = ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | ((blue & 0xF8) >> 3);
                break;

              case 16:
              {
                uint8_t lsb = input_buffer[in_idx++];
                uint8_t msb = input_buffer[in_idx++];
                if (format == 0)
                { // 555
                  blue = (lsb & 0x1F) << 3;
                  green = ((msb & 0x03) << 6) | ((lsb & 0xE0) >> 2);
                  red = (msb & 0x7C) << 1;
                  color = ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | ((blue & 0xF8) >> 3);
                }
                else
                { // 565
                  blue = (lsb & 0x1F) << 3;
                  green = ((msb & 0x07) << 5) | ((lsb & 0xE0) >> 3);
                  red = (msb & 0xF8);
                  color = (msb << 8) | lsb;
                }
                whitish = with_color ? ((red > 0x80) && (green > 0x80) && (blue > 0x80)) : ((red + green + blue) > 3 * 0x80);   // whitish
                lightgrey = with_color ? ((red > 0x60) && (green > 0x60) && (blue > 0x60)) : ((red + green + blue) > 3 * 0x60); // lightgrey
                darkgrey = with_color ? ((red > 0x40) && (green > 0x40) && (blue > 0x40)) : ((red + green + blue) > 3 * 0x40);  // darkgrey
                colored = (red > 0xF0) || ((green > 0xF0) && (blue > 0xF0));                                                    // reddish or yellowish?
              }
              break;

              case 1:
              case 2:
              case 4:
              case 8:
              {
                if (0 == in_bits)
                {
                  in_byte = input_buffer[in_idx++];
                  in_bits = 8;
                }
                uint16_t pn = (in_byte >> bitshift) & bitmask;
                whitish = mono_palette_buffer[pn / 8] & (0x1 << pn % 8);
                colored = color_palette_buffer[pn / 8] & (0x1 << pn % 8);
                in_byte <<= depth;
                in_bits -= depth;
                color = rgb_palette_buffer[pn];

                if (grayscale)
                {
                  switch (pn)
                  {
                    case 1:
                      lightgrey = true;
                      break;
                    case 2:
                    case 3:
                      darkgrey = true;
                      break;
                    case 4:
                      whitish = true;
                      break;
                  }
                }
              }
              break;
            }

            if (with_color && has_multicolors)
            {
              // keep color
            }
            else if (whitish)
            {
              color = GxEPD_WHITE;
            }
            else if (grayscale && lightgrey)
            {
              color = GxEPD_LIGHTGREY;
            }
            else if (grayscale && darkgrey)
            {
              color = GxEPD_DARKGREY;
            }
            else if (colored && with_color)
            {
              color = GxEPD_COLORED;
            }
            else
            {
              color = GxEPD_BLACK;
            }

            uint16_t yrow = y + (flip ? h - row - 1 : row);
            Display::drawPixel(x + col, yrow, color);
          } // end col
        } // end row
      } // end block

      Serial.print("bytes read ");
      Serial.println(bytes_read);
    }
  }
  else if (header == 0x315A || header == 0x325A || header == 0x335A)
  {
    // ZivyObraz RLE formats
    // Z1 (0x315A): 1 byte color + 1 byte repetition count
    // Z2 (0x325A): 2 bits color + 6 bits count
    // Z3 (0x335A): 3 bits color + 5 bits count

    if (header == 0x315A) Serial.println("Got format Z1, processing");
    else if (header == 0x325A) Serial.println("Got format Z2, processing");
    else Serial.println("Got format Z3, processing");

    uint32_t bytes_read = 2; // Already read header
    uint16_t w = Display::getWidth();
    uint16_t h = Display::getHeight();
    uint8_t pixel_color, count, compressed;
    uint16_t color;
    valid = true;

    uint16_t color2 = GxEPD_RED;
    uint16_t color3 = GxEPD_YELLOW;

#if (defined TYPE_BW) || (defined TYPE_GRAYSCALE)
    color2 = GxEPD_LIGHTGREY;
    color3 = GxEPD_DARKGREY;
#endif

    for (uint16_t row = 0; row < h; row++)
    {
      if (!http.isConnected()) break;

      for (uint16_t col = 0; col < w; col++)
      {
        yield();

        if (!valid)
        {
          printReadError(bytes_read);
          break;
        }

        if (!http.isConnected())
        {
          printReadError(bytes_read);
          break;
        }

        // Read pixel data based on format
        if (header == 0x315A)
        {
          // Z1: 1 byte color + 1 byte count
          pixel_color = http.readByteValid(&valid);
          if (!valid)
          {
            printReadError(bytes_read);
            break;
          }
          count = http.readByteValid(&valid);
          if (!valid)
          {
            printReadError(bytes_read);
            break;
          }
          bytes_read += 2;
        }
        else if (header == 0x325A)
        {
          // Z2: 2 bits color + 6 bits count
          compressed = http.readByteValid(&valid);
          if (!valid)
          {
            printReadError(bytes_read);
            break;
          }
          count = compressed & 0b00111111;
          pixel_color = (compressed & 0b11000000) >> 6;
          bytes_read++;
        }
        else if (header == 0x335A)
        {
          // Z3: 3 bits color + 5 bits count
          compressed = http.readByteValid(&valid);
          if (!valid)
          {
            printReadError(bytes_read);
            break;
          }
          count = compressed & 0b00011111;
          pixel_color = (compressed & 0b11100000) >> 5;
          bytes_read++;
        }

        // Map pixel color
        switch (pixel_color)
        {
          case 0x0:
            color = GxEPD_WHITE;
            break;
          case 0x1:
            color = GxEPD_BLACK;
            break;
          case 0x2:
            color = color2;
            break;
          case 0x3:
            color = color3;
            break;
#ifdef TYPE_7C
          case 0x4:
            color = GxEPD_GREEN;
            break;
          case 0x5:
            color = GxEPD_BLUE;
            break;
          case 0x6:
            color = GxEPD_ORANGE;
            break;
#endif
        }

        // Debug
        /*
        if (bytes_read < 20)
        {
          Serial.print("count: "); Serial.print(count); Serial.print(" pixel: "); Serial.println(color);
        }
        /* */

        // Draw pixels (count-1 repetitions)
        for (uint8_t i = 0; i < count - 1; i++)
        {
          yield();
          Display::drawPixel(col, row, color);

          if ((count > 1) && (++col == w))
          {
            col = 0;
            row++;
          }
        }

        Display::drawPixel(col, row, color);
      } // end col
    } // end row

    Serial.print("bytes read ");
    Serial.println(bytes_read);
  }
  else
  {
    Serial.print("Format not handled, got: 0x");
    Serial.println(header, HEX);
    StateManager::setSleepDuration(StateManager::DEFAULT_SLEEP_SECONDS);
    StateManager::setTimestamp(0);
    valid = false;
  }

  http.stop();

  if (!valid)
  {
    Serial.println("Invalid image format");
  }

  Serial.print("loaded in ");
  Serial.print(millis() - startTime);
  Serial.println(" ms");
}

} // namespace ImageHandler
