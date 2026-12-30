/*
 * MIT License
 *
 * Copyright (c) 2020 NUbots
 *
 * This file is part of the NUbots codebase.
 * See https://github.com/NUbots/NUbots for further info.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#include "Decompressor.hpp"

#include <fmt/format.h>
#include <turbojpeg.h>

#include "utility/vision/fourcc.hpp"

namespace module::input::decompressor::turbojpeg {

    Decompressor::Decompressor(const uint32_t& width, const uint32_t& height, const uint32_t& format)
        : output_fourcc(utility::vision::decompressed_fourcc(format)) {

        // If this is a mosaic format, build a mosaic table
        if (utility::vision::Mosaic::size(output_fourcc) > 1) {
            mosaic = utility::vision::Mosaic(width, height, output_fourcc);
        }
    }

    std::pair<std::vector<uint8_t>, int> Decompressor::decompress(const std::vector<uint8_t>& data) {

        static thread_local tjhandle decompressor = tjInitDecompress();

        // Read the header
        int width   = 0;
        int height  = 0;
        int subsamp = 0;

        // We need to provide the data as a uint8_t* however it is a const uint8_t* here
        // Our only options are to copy or to const cast :(
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast)
        tjDecompressHeader2(decompressor, const_cast<uint8_t*>(data.data()), data.size(), &width, &height, &subsamp);

        // Work out what we decode as
        const TJPF code = mosaic || subsamp == TJSAMP::TJSAMP_GRAY ? TJPF::TJPF_GRAY : TJPF::TJPF_RGB;

        // Decode the image
        std::vector<uint8_t> output(static_cast<size_t>(width) * height * (code == TJPF::TJPF_GRAY ? 1 : 3));
        tjDecompress2(decompressor,
                      data.data(),
                      data.size(),
                      output.data(),
                      width,
                      0 /*pitch*/,
                      height,
                      code,
                      TJFLAG_FASTDCT);

        // If we were a mosaic then permute it back
        if (mosaic) {
            output = mosaic.unpermute(output);
        }

        // Work out what the fourcc of the image should be
        uint32_t fourcc = output_fourcc;
        if (fourcc == utility::vision::fourcc("JPEG")) {
            fourcc = subsamp == TJSAMP::TJSAMP_GRAY ? utility::vision::fourcc("GREY") : utility::vision::fourcc("RGB3");
        }

        return {std::move(output), fourcc};
    }

}  // namespace module::input::decompressor::turbojpeg
