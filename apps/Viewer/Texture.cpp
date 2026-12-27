/*
 * Texture.cpp
 *
 * Copyright (c) 2014-2025 SEACAVE
 *
 * Author(s):
 *
 *      cDc <cdc.seacave@gmail.com>
 *
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 *
 * Additional Terms:
 *
 *      You are required to preserve legal notices and author attributions in
 *      that material or in the Appropriate Legal Notices displayed by works
 *      containing it.
 */

#include "Common.h"
#include "Texture.h"

using namespace VIEWER;

Texture::Texture()
	: texID(0), width(0), height(0), channels(0) {}

Texture::~Texture() {
	Release();
}

Texture::Texture(Texture&& other) noexcept
	: texID(other.texID), width(other.width), height(other.height), channels(other.channels) {
	other.texID = 0;
	other.width = other.height = other.channels = 0;
}

Texture& Texture::operator=(Texture&& other) noexcept {
	if (this != &other) {
		Release();
		texID = other.texID;
		width = other.width;
		height = other.height;
		channels = other.channels;
		other.texID = 0;
		other.width = other.height = other.channels = 0;
	}
	return *this;
}

// Create texture from an OpenCV image:
//  - genMipmaps: if true, generate mipmaps and set min filter to a mipmap-friendly filter.
//  - srgb: if true, use sRGB internal formats (when available) for correct colorspace on upload.
bool Texture::Create(cv::InputArray img, bool genMipmaps, bool srgb) {
	if (img.empty())
		return false;
	Release();

	ASSERT(img.depth() == CV_8U, "Expect 8-bit images");
	cv::Mat image(img.getMat());
	channels = image.channels();

	GLint maxTexSize = 0;
	GL_CHECK(glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTexSize));
	if (maxTexSize > 0 && (image.cols > maxTexSize || image.rows > maxTexSize)) {
		const double scale = static_cast<double>(maxTexSize) / static_cast<double>(MAXF(image.cols, image.rows));
		const int newW = MAXF(1, static_cast<int>(image.cols * scale));
		const int newH = MAXF(1, static_cast<int>(image.rows * scale));
		DEBUG("Downscaling texture from %dx%d to %dx%d (GL_MAX_TEXTURE_SIZE=%d)", image.cols, image.rows, newW, newH, maxTexSize);
		cv::Mat resized;
		cv::resize(image, resized, cv::Size(newW, newH), 0.0, 0.0, cv::INTER_AREA);
		image = resized;
	}
	width = image.cols;
	height = image.rows;

	GLenum internalFormat = GL_RGB8;
	GLenum pixelFormat = GL_BGR;
	switch (channels) {
	case 1:
		internalFormat = GL_R8;
		pixelFormat = GL_RED;
		break;
	case 3:
		internalFormat = srgb ? GL_SRGB8 : GL_RGB8;
		pixelFormat = GL_BGR;
		break;
	case 4:
		internalFormat = srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8;
		pixelFormat = GL_BGRA;
		break;
	default:
		// Unsupported
		return false;
	}

	GL_CHECK(glGenTextures(1, &texID));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, texID));

	GL_CHECK(glPixelStorei(GL_UNPACK_ALIGNMENT, 1));
	if (!image.isContinuous() && (image.step % image.elemSize() != 0))
		image = image.clone();
	const int rowStrideElems = static_cast<int>(image.step / image.elemSize());
	const bool nonContiguous = !image.isContinuous() && rowStrideElems != width;
	if (nonContiguous)
		GL_CHECK(glPixelStorei(GL_UNPACK_ROW_LENGTH, rowStrideElems));
	GL_CHECK(glTexImage2D(GL_TEXTURE_2D, 0, internalFormat, width, height, 0, pixelFormat, GL_UNSIGNED_BYTE, image.ptr<uint8_t>()));
	if (nonContiguous)
		GL_CHECK(glPixelStorei(GL_UNPACK_ROW_LENGTH, 0));

	if (genMipmaps) {
		GL_CHECK(glGenerateMipmap(GL_TEXTURE_2D));
		GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR));
		// Apply anisotropic filtering when supported (major sharpness gain at oblique angles)
		#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
		#define GL_TEXTURE_MAX_ANISOTROPY_EXT 0x84FE
		#endif
		#ifndef GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT
		#define GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT 0x84FF
		#endif
		static int s_anisoChecked = 0;
		static float s_maxAniso = 0.f;
		if (s_anisoChecked == 0) {
			s_anisoChecked = 1;
			#ifdef GLAD_GL_VERSION_4_6
			if (GLAD_GL_VERSION_4_6) {
				glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY, &s_maxAniso);
			} else
			#endif
			{
				GLint numExt = 0;
				glGetIntegerv(GL_NUM_EXTENSIONS, &numExt);
				for (GLint i = 0; i < numExt; ++i) {
					const char* ext = reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, static_cast<GLuint>(i)));
					if (ext && strcmp(ext, "GL_EXT_texture_filter_anisotropic") == 0) {
						glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &s_maxAniso);
						break;
					}
				}
			}
		}
		if (s_maxAniso > 1.f)
			GL_CHECK(glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, MINF(16.f, s_maxAniso)));
	} else {
		GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR));
	}
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE));
	return true;
}

void Texture::Release() {
	if (texID) {
		GL_CHECK(glDeleteTextures(1, &texID));
		texID = 0;
	}
	width = height = channels = 0;
}

void Texture::Bind() const {
	ASSERT(texID);
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, texID));
}
/*----------------------------------------------------------------*/
