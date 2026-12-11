//#define CONFIG_ESP32 0

//#include <chrono>

#include <stdint.h>
#include <cstring>

#include <fstream>
#include <iostream>
#include <string>

#include "mjpegw.h"

#include "header.h"
#include "LPC/lpc.h"
#include "FS.h"
#include "SD_MMC.h"
#include "SDMMC.h"

#include "variables.h"

extern char path_c[80];

// 1 = logs de diagnostic du decodage (MB, coefficients, pixels) ; 0 = desactives
#define LPC_DEBUG_LOGS 0

const char *get_filename_ext(const char *filename);

static inline uint8_t clamp(int v)
{
	if (v < 0) return 0;
	if (v > 255) return 255;
	return v;
}

// Writes the JPEG produced by jpge directly to an SD file
struct sd_jpg_stream_t : public jpge::output_stream
{
	File &file;
	size_t total;
	sd_jpg_stream_t(File &f) : file(f), total(0) {}

	bool put_buf(const void *buf, int len) override
	{
		if (!buf)
			return true;
		if (file.write((const uint8_t*)buf, len) != (size_t)len)
			return false;
		total += len;
		return true;
	}
	size_t get_size() const override { return total; }
};

struct img_data_t
{
	int w, h;
	const char *name;

	uint8_t *bytes;
	size_t bytes_len;

	void alloc()
	{
		// RGB888
		bytes_len = w * h * 3 * sizeof(uint8_t);
		bytes = (uint8_t*)malloc(bytes_len);
		memset(bytes, 0, bytes_len);
	}

	img_data_t(int width, int height):
		w(width), h(height), bytes(NULL)
	{
		alloc();
	}

	~img_data_t()
	{
		if (bytes != NULL)
		{
			free(bytes);
			bytes = NULL;
		}
	}

	img_data_t(const char *_name):
		name(_name), w(800), h(600), bytes(NULL)
	{
		printf(">>>> %s\n\r", name);
		std::ifstream file(name, std::ios_base::binary);
		if (!file)
		{
			Serial.printf("File not found\n\r");
			return;
		}

		std::string jpeg(std::istreambuf_iterator<char>(file), (std::istreambuf_iterator<char>()));

			// Lightweight JPEG size probe: scan for SOF marker (0xFFC0 or 0xFFC2) and read
			// height/width. This is faster than a full decode and avoids an extra decode
			// when only dimensions are needed.
			auto getJpegSizeFromBuffer = [](const uint8_t *buf, size_t len, int &out_w, int &out_h)->bool {
				for (size_t i = 0; i + 9 < len; i++) {
					if (buf[i] == 0xFF && buf[i+1] == 0xC0) {
						out_h = (buf[i+5] << 8) + buf[i+6];
						out_w = (buf[i+7] << 8) + buf[i+8];
						if ((out_w>100) && (out_w<2000) && (out_h>50) && (out_h<2000)) 
							return true;
						else
							return false;
					}
				}
				return false;
			};

			int iw = 0, ih = 0;
			uint8_t *jpg_cast = (uint8_t*)jpeg.c_str();
			if (!getJpegSizeFromBuffer(jpg_cast, jpeg.size(), iw, ih)) {
				Serial.printf("Failed to read JPEG size\n\r");
				return;
			}

			w = iw; h = ih;
			alloc();

			// Decode using SDK-style fmt2rgb888 (4-arg). We pre-read the dimensions to
			// allocate the RGB buffer correctly and avoid a separate heavy decode for dims.
			if (!fmt2rgb888(jpg_cast, jpeg.size(), PIXFORMAT_JPEG, bytes)) {
				Serial.printf("JPEG decode failed\n\r");
				if (bytes) { free(bytes); bytes = NULL; }
				return;
			}
		}

	bool dump_jpg(const char *path, uint8_t quality) // quality is in [1, 100]
	{
		if (bytes == NULL)
			return false;

		// Same path as the Windows decoder: project's jpge, RGB order, H2V1
		File file = SD_MMC.open(path, FILE_WRITE);
		if (!file) {
			Serial.printf("Cannot open JPEG output on SD: %s\n\r", path);
			return false;
		}

		sd_jpg_stream_t stream(file);
		jpge::params comp_params;
		comp_params.m_quality = quality;
		comp_params.m_subsampling = jpge::H2V1;

		bool ok;
		{
			jpge::jpeg_encoder enc;
			ok = enc.init(&stream, w, h, 3, comp_params);
			for (int y = 0; ok && y < h; y++)
				ok = enc.process_scanline(bytes + (size_t)y * w * 3);
			if (ok)
				ok = enc.process_scanline(NULL);
			enc.deinit();
		}

		file.flush();
		file.close();

		if (!ok) {
			Serial.println("JPEG encoding failed\n\r");
			return false;
		}

		if (log_detail>=2) Serial.printf("JPEG saved to SD: %s (%u bytes)\n\r", path, (unsigned)stream.total);
		return true;
	}

	void dump_bmp(const char *path)
	{
		uint8_t *bmp;
		size_t bmp_len;
		fmt2bmp(bytes, bytes_len, w, h, PIXFORMAT_RGB888, &bmp, &bmp_len);

		std::ofstream file(path, std::ios::binary);
		for (int i = 0; i < bmp_len; i++)
			file << bmp[i];

		free(bmp);
	}
};

/// FILE STREAMS

/*#if CONFIG_ESP32
struct decoder_filestream_t : public lpc_stream_out_t
{
	File file;
	decoder_filestream_t(fs::FS &fs, const char *path)
	{
		file = fs.open(path, FILE_WRITE);
		assert(file);
	}
	~decoder_filestream_t()
	{
		file.close();
	}
	void write(const uint8_t *data, size_t size) override
	{
		file.write(data, size);
	}
};
#else*/
struct decoder_filestream_t : public lpc_stream_in_t
{
	FILE *file;
	decoder_filestream_t(const char *path, const char *mode) { file = fopen(path, mode); }
	~decoder_filestream_t() { if (file) fclose(file); }
	bool is_open() const { return file != NULL; }

	size_t read(uint8_t *data, size_t size) override { return fread(data, 1, size, file); }
};
//#endif

bool file_exists(const char *name)
{
	return SD_MMC.exists(name);
}


/// MAIN LOOP

uint8_t lpc_to_avi(lpc_decoder_t &lpc, const char *path)
{
	const lpc_settings_t settings = lpc.get_settings();
	if (settings.width == 0 || settings.height == 0 || settings.frame_count == 0
		|| (size_t)settings.width > SIZE_MAX / 3 / settings.height) {
		Serial.println("Invalid LPC dimensions or frame count for AVI output");
		return 1;
	}

	std::string output = path;
	output.replace(output.find_last_of('.'), std::string::npos, ".avi");

	size_t bytes_len = (size_t)settings.width * settings.height * 3;
	uint8_t* bytes = (uint8_t*)malloc(bytes_len);
	if (!bytes) {
		Serial.println("Failed to allocate RGB frame buffer for AVI decoding");
		return 1;
	}

	uint32_t microsec_per_frame = settings.frequency > 0
		? (uint32_t)settings.frequency * 100000U
		: 1000000U;
	struct mjpegw_context *avi = mjpegw_open(output.c_str(), settings.width, settings.height,
		microsec_per_frame, 60, settings.frame_count, NULL);
	if (!avi) {
		free(bytes);
		Serial.println("Failed to open AVI output for LPC decoding");
		return 1;
	}

	uint8_t result = 0;
	for (int i = 0; i < settings.frame_count; i++)
	{
		lpc.decode_frame(bytes);
		if (log_detail>=3) Serial.printf("Decoded image %d/%d\n\r", i + 1, settings.frame_count);
		if (!mjpegw_add_frame(avi, bytes, 3)) {
			Serial.printf("Failed to encode AVI frame %d\n\r", i);
			result = 1;
			break;
		}
	}

	free(bytes);
	mjpegw_close(avi);

	return result;
}


uint8_t lpc_to_jpeg(lpc_decoder_t &lpc, const char *path)
{
	const lpc_settings_t settings = lpc.get_settings();

	std::string output = path;
	output.replace(output.find_last_of('.'), std::string::npos, ".jpg");
	if (log_detail>=4) Serial.printf("Encoding to JPEG: %s\n\r", output.c_str());

	{
		img_data_t img_rgb(settings.width, settings.height);
		lpc.decode_frame(img_rgb.bytes);
		if (log_detail>=3) Serial.printf("Decoded image 1/1\n\r");

		// Logs de diagnostic : passer LPC_DEBUG_LOGS a 1 (defini en haut du fichier) pour les reactiver
#if LPC_DEBUG_LOGS
		const uint8_t *p = img_rgb.bytes;
		int W = settings.width;
		Serial.printf("px(0,0)=%d,%d,%d px(0,1)=%d,%d,%d px(5,0)=%d,%d,%d px(5,1)=%d,%d,%d\n\r",
			p[0], p[1], p[2], p[W*3], p[W*3+1], p[W*3+2],
			p[15], p[16], p[17], p[W*3+15], p[W*3+16], p[W*3+17]);
		Serial.printf("lignes0/1 identiques: %d\n\r", memcmp(p, p + W*3, W*3) == 0);
		{
			int sameAsRow0 = 0, firstDiffX = -1;
			for (int yy = 1; yy < settings.height; yy++)
				if (memcmp(p, p + yy*W*3, W*3) == 0) sameAsRow0++;
			for (int xx = 0; xx < W*3; xx++)
				if (p[xx] != p[W*3 + xx]) { firstDiffX = xx / 3; break; }
			Serial.printf("lignes identiques a la ligne 0: %d/%d, 1er x different (ligne1): %d\n\r",
				sameAsRow0, (int)settings.height - 1, firstDiffX);
			int cx = W - 5, cy = settings.height - 3;
			const uint8_t *c = p + (cy*W + cx) * 3;
			Serial.printf("bas-droite(%d,%d)=%d,%d,%d y+1=%d,%d,%d y+2=%d,%d,%d x-4=%d,%d,%d\n\r", cx, cy,
				c[0], c[1], c[2], c[W*3], c[W*3+1], c[W*3+2],
				c[2*W*3], c[2*W*3+1], c[2*W*3+2], c[-12], c[-11], c[-10]);
		}
#endif

		if (!img_rgb.dump_jpg(output.c_str(), 100))
			return 1;
	}


	return 0;
}

void get_jpeg_size2(const char *path, uint16_t *width, uint16_t *height)
{
	decoder_filestream_t stream(path, "rb");

    int off = 0;
    while(!stream.empty())
	{
        uint8_t mrkr = stream.read_byte();
        if (mrkr == 0xff) continue;
        
        if(mrkr==0xd8) continue;    // SOI
        if(mrkr==0xd9) break;       // EOI
        if(0xd0<=mrkr && mrkr<=0xd7) continue;
        if(mrkr==0x01) continue;    // TEM
        
        int len = stream.read_uint16();
        
        if (mrkr==0xc0)
		{
			int bpc = stream.read_byte();
            *height = stream.read_uint16();
            *width  = stream.read_uint16();
			return;
        }

		stream.read_bytes(NULL, len - 2);
    }
}

uint8_t decodeFile()
{
	// le path du fichier a décoder est dans la variable path_c

	if (file_exists(path_c))
	{
		if (strcmp(get_filename_ext(path_c), "lpc") == 0)
		{
			String stream_path = String("/sdcard") + path_c;
			decoder_filestream_t stream(stream_path.c_str(), "rb");
			if (!stream.is_open()) {
				Serial.printf("Failed to open LPC input: %s\n\r", stream_path.c_str());
				Serial.println("LPC decoding process finished with an error");
				return 1;
			}
			lpc_decoder_t decoder;
			decoder.open(&stream);
			#if LPC_DEBUG_LOGS
						Serial.printf("fread test, empty=%d\n", (int)stream.empty());
			#endif

			const lpc_settings_t settings = decoder.get_settings();
			if (log_detail>=2) printf("Decoding %d frames of size (%dx%d), LPC quality=%d\n\r", settings.frame_count, settings.width, settings.height, settings.quality);
			uint8_t res=1;
			if (settings.frame_count > 1)
				res = lpc_to_avi(decoder, path_c);
			else if (settings.frame_count == 1)
				res = lpc_to_jpeg(decoder, path_c);

			decoder.close();
			if (res == 0) {
				if (log_detail>=3) Serial.printf("LPC decoding process finished successfully (%d image(s))\n\r", settings.frame_count);
			}
			else
				Serial.printf("LPC decoding process finished with error code %u\n\r", res);
			return res;
		}

		Serial.println("LPC decoding process finished with an error: input is not an LPC file");
		return 1;
	}

	Serial.println("LPC decoding process finished with an error: input file not found");
	return 1;
}
