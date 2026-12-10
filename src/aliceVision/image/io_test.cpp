// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/system/Logger.hpp>

#include <aliceVision/image/io.hpp>

#include <OpenImageIO/imagebufalgo.h>

#define BOOST_TEST_MODULE imageIO

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <iostream>
#include <vector>
#include <string>

using namespace aliceVision;
using namespace aliceVision::image;
using std::string;

// tested extensions
static std::vector<std::string> extensions = {"jpg", "png", "pgm", "ppm", "tiff", "exr"};

BOOST_AUTO_TEST_CASE(read_unexisting)
{
    Image<unsigned char> image;
    const std::string filename = string(THIS_SOURCE_DIR) + "/unexisting.jpg";
    BOOST_CHECK_THROW(readImage(filename, image, image::EImageColorSpace::NO_CONVERSION), std::exception);
}

BOOST_AUTO_TEST_CASE(read_jpg_grayscale)
{
    Image<unsigned char> image;
    const std::string jpg_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_monochrome.jpg";
    BOOST_CHECK_NO_THROW(readImage(jpg_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(1, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0), (unsigned char)255);
    BOOST_CHECK_EQUAL(image(0, 1), (unsigned char)0);
}

BOOST_AUTO_TEST_CASE(read_jpg_rgb)
{
    Image<RGBColor> image;
    const std::string jpg_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_color.jpg";
    BOOST_CHECK_NO_THROW(readImage(jpg_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(3, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0).r(), 255);
    BOOST_CHECK_EQUAL(image(0, 0).g(), 125);
    BOOST_CHECK_EQUAL(image(0, 0).b(), 11);
    BOOST_CHECK_EQUAL(image(0, 1).r(), 20);
    BOOST_CHECK_EQUAL(image(0, 1).g(), 127);
    BOOST_CHECK_EQUAL(image(0, 1).b(), 255);
}

BOOST_AUTO_TEST_CASE(read_png_grayscale)
{
    Image<unsigned char> image;
    const std::string png_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_monochrome.png";
    BOOST_CHECK_NO_THROW(readImage(png_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(1, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0), (unsigned char)255);
    BOOST_CHECK_EQUAL(image(0, 1), (unsigned char)0);
}

BOOST_AUTO_TEST_CASE(read_png_rgb)
{
    Image<RGBColor> image;
    const std::string png_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_color.png";
    BOOST_CHECK_NO_THROW(readImage(png_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(3, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0).r(), 255);
    BOOST_CHECK_EQUAL(image(0, 0).g(), 125);
    BOOST_CHECK_EQUAL(image(0, 0).b(), 10);
    BOOST_CHECK_EQUAL(image(0, 1).r(), 20);
    BOOST_CHECK_EQUAL(image(0, 1).g(), 127);
    BOOST_CHECK_EQUAL(image(0, 1).b(), 255);
}

BOOST_AUTO_TEST_CASE(read_png_rgba)
{
    Image<RGBAColor> image;
    const std::string png_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_color.png";
    BOOST_CHECK_NO_THROW(readImage(png_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(4, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0).r(), 255);
    BOOST_CHECK_EQUAL(image(0, 0).g(), 125);
    BOOST_CHECK_EQUAL(image(0, 0).b(), 10);
    BOOST_CHECK_EQUAL(image(0, 0).a(), 255);
    BOOST_CHECK_EQUAL(image(0, 1).r(), 20);
    BOOST_CHECK_EQUAL(image(0, 1).g(), 127);
    BOOST_CHECK_EQUAL(image(0, 1).b(), 255);
    BOOST_CHECK_EQUAL(image(0, 0).a(), 255);
}

BOOST_AUTO_TEST_CASE(read_pgm)
{
    Image<unsigned char> image;
    const std::string pgm_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels.pgm";
    BOOST_CHECK_NO_THROW(readImage(pgm_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(1, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0), (unsigned char)255);
    BOOST_CHECK_EQUAL(image(0, 1), (unsigned char)0);
}

BOOST_AUTO_TEST_CASE(read_pgm_withcomments)
{
    Image<unsigned char> image;
    const std::string pgm_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_gray.pgm";
    BOOST_CHECK_NO_THROW(readImage(pgm_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(1, image.depth());
    BOOST_CHECK_EQUAL(image(0, 0), (unsigned char)255);
    BOOST_CHECK_EQUAL(image(0, 1), (unsigned char)0);
}

BOOST_AUTO_TEST_CASE(read_ppm)
{
    Image<RGBColor> image;
    const std::string ppm_filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels.ppm";
    BOOST_CHECK_NO_THROW(readImage(ppm_filename, image, image::EImageColorSpace::NO_CONVERSION));
    BOOST_CHECK_EQUAL(2, image.width());
    BOOST_CHECK_EQUAL(1, image.height());
    BOOST_CHECK_EQUAL(3, image.depth());

    BOOST_CHECK_EQUAL(image(0, 0).r(), 255);
    BOOST_CHECK_EQUAL(image(0, 0).g(), 255);
    BOOST_CHECK_EQUAL(image(0, 0).b(), 255);
    BOOST_CHECK_EQUAL(image(0, 1).r(), 0);
    BOOST_CHECK_EQUAL(image(0, 1).g(), 0);
    BOOST_CHECK_EQUAL(image(0, 1).b(), 0);
}

BOOST_AUTO_TEST_CASE(read_write_grayscale)
{
    Image<unsigned char> image(1, 2);
    image(0, 0) = 255;
    image(1, 0) = 0;

    for (const auto& extension : extensions)
    {
        const std::string filename = "test_write." + extension;
        BOOST_CHECK_NO_THROW(writeImage(filename, image, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::NO_CONVERSION)));

        Image<unsigned char> read_image;
        BOOST_CHECK_NO_THROW(readImage(filename, read_image, image::EImageColorSpace::NO_CONVERSION));
        BOOST_CHECK_EQUAL(read_image(0, 0), image(0, 0));
        BOOST_CHECK_EQUAL(read_image(1, 0), image(1, 0));
        remove(filename.c_str());
    }
}

BOOST_AUTO_TEST_CASE(read_write_rgb)
{
    Image<RGBColor> image(1, 2);
    image(0, 0) = RGBColor(255, 0, 255);
    image(1, 0) = RGBColor(0, 255, 0);

    for (const auto& extension : extensions)
    {
        const std::string filename = "test_write_rgb." + extension;
        BOOST_CHECK_NO_THROW(writeImage(filename, image, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::NO_CONVERSION)));

        Image<RGBColor> read_image;
        BOOST_CHECK_NO_THROW(readImage(filename, read_image, image::EImageColorSpace::NO_CONVERSION));

        if (extension != "jpg")
        {
            // doesn't have compression
            BOOST_CHECK_EQUAL(read_image(0, 0).r(), image(0, 0).r());
            BOOST_CHECK_EQUAL(read_image(0, 0).g(), image(0, 0).g());
            BOOST_CHECK_EQUAL(read_image(0, 0).b(), image(0, 0).b());
            BOOST_CHECK_EQUAL(read_image(1, 0).r(), image(1, 0).r());
            BOOST_CHECK_EQUAL(read_image(1, 0).g(), image(1, 0).g());
            BOOST_CHECK_EQUAL(read_image(1, 0).b(), image(1, 0).b());
        }
        remove(filename.c_str());
    }
}

BOOST_AUTO_TEST_CASE(read_write_rgba)
{
    Image<RGBAColor> image(1, 2);
    image(0, 0) = RGBAColor(255, 0, 255, 255);
    image(1, 0) = RGBAColor(0, 255, 0, 255);

    for (const auto& extension : extensions)
    {
        if (extension == "jpg" || extension == "pgm" || extension == "ppm")
            continue;  // doesn't support 4 channels

        const std::string filename = "test_write_rgba." + extension;
        BOOST_CHECK_NO_THROW(writeImage(filename, image, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::NO_CONVERSION)));

        Image<RGBAColor> read_image;
        BOOST_CHECK_NO_THROW(readImage(filename, read_image, image::EImageColorSpace::NO_CONVERSION));
        BOOST_CHECK_EQUAL(read_image(0, 0).r(), image(0, 0).r());
        BOOST_CHECK_EQUAL(read_image(0, 0).g(), image(0, 0).g());
        BOOST_CHECK_EQUAL(read_image(0, 0).b(), image(0, 0).b());
        BOOST_CHECK_EQUAL(read_image(0, 0).a(), image(0, 0).a());
        BOOST_CHECK_EQUAL(read_image(1, 0).r(), image(1, 0).r());
        BOOST_CHECK_EQUAL(read_image(1, 0).g(), image(1, 0).g());
        BOOST_CHECK_EQUAL(read_image(1, 0).b(), image(1, 0).b());
        BOOST_CHECK_EQUAL(read_image(1, 0).a(), image(1, 0).a());
        remove(filename.c_str());
    }
}

BOOST_AUTO_TEST_CASE(read_write_from_rgb_to_grayscale)
{
    Image<RGBColor> imageRGB(1, 2);
    imageRGB(0, 0) = RGBColor(0, 0, 0);
    imageRGB(1, 0) = RGBColor(255, 255, 255);

    Image<unsigned char> imageGrayscale(1, 2);
    imageGrayscale(0, 0) = 0;
    imageGrayscale(1, 0) = 255;

    for (const auto& extension : extensions)
    {
        const std::string filename = "test_write_from_grayscale." + extension;
        BOOST_CHECK_NO_THROW(writeImage(filename, imageRGB, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::NO_CONVERSION)));

        Image<unsigned char> read_image;
        BOOST_CHECK_NO_THROW(readImage(filename, read_image, image::EImageColorSpace::NO_CONVERSION));
        // BOOST_CHECK_EQUAL(read_image, imageGrayscale);
        remove(filename.c_str());
    }
}

BOOST_AUTO_TEST_CASE(read_write_from_grayscale_to_rgb)
{
    Image<RGBColor> imageRGB(1, 2);
    imageRGB(0, 0) = RGBColor(0, 0, 0);
    imageRGB(1, 0) = RGBColor(255, 255, 255);

    Image<unsigned char> imageGrayscale(1, 2);
    imageGrayscale(0, 0) = 0;
    imageGrayscale(1, 0) = 255;

    for (const auto& extension : extensions)
    {
        const std::string filename = "test_write_from_rgb." + extension;
        BOOST_CHECK_NO_THROW(writeImage(filename, imageGrayscale, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::NO_CONVERSION)));

        Image<RGBColor> read_image;
        BOOST_CHECK_NO_THROW(readImage(filename, read_image, image::EImageColorSpace::NO_CONVERSION));
        BOOST_CHECK_EQUAL(read_image(0, 0).r(), imageRGB(0, 0).r());
        BOOST_CHECK_EQUAL(read_image(0, 0).g(), imageRGB(0, 0).g());
        BOOST_CHECK_EQUAL(read_image(0, 0).b(), imageRGB(0, 0).b());
        BOOST_CHECK_EQUAL(read_image(1, 0).r(), imageRGB(1, 0).r());
        BOOST_CHECK_EQUAL(read_image(1, 0).g(), imageRGB(1, 0).g());
        BOOST_CHECK_EQUAL(read_image(1, 0).b(), imageRGB(1, 0).b());
        remove(filename.c_str());
    }
}

/**
 * @brief Load the whole content of a file into a byte buffer.
 * @param[in] filename File to read.
 * @return The file bytes, empty if the file cannot be read.
 */
static std::vector<char> readFileBytes(const std::string& filename)
{
    std::ifstream stream(filename, std::ios::binary);
    return std::vector<char>(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

/**
 * @brief Check that readImageFromMemory decodes a file exactly as readImage does.
 * @param[in] filename Image file.
 * @param[in] formatHint Extension passed to readImageFromMemory.
 * @param[in] colorSpace Working color space used for both reads.
 */
template<typename T>
static void checkReadFromMemoryMatchesFile(const std::string& filename, const std::string& formatHint, image::EImageColorSpace colorSpace)
{
    const std::vector<char> bytes = readFileBytes(filename);
    BOOST_REQUIRE(!bytes.empty());

    Image<T> fromFile;
    Image<T> fromMemory;
    BOOST_REQUIRE_NO_THROW(readImage(filename, fromFile, colorSpace));
    BOOST_REQUIRE_NO_THROW(readImageFromMemory(bytes.data(), bytes.size(), formatHint, fromMemory, colorSpace));

    BOOST_REQUIRE_EQUAL(fromMemory.width(), fromFile.width());
    BOOST_REQUIRE_EQUAL(fromMemory.height(), fromFile.height());
    for (int y = 0; y < fromFile.height(); ++y)
    {
        for (int x = 0; x < fromFile.width(); ++x)
        {
            BOOST_CHECK(fromMemory(y, x) == fromFile(y, x));
        }
    }
}

BOOST_AUTO_TEST_CASE(read_from_memory_png)
{
    const std::string filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_color.png";
    checkReadFromMemoryMatchesFile<RGBAColor>(filename, "png", image::EImageColorSpace::NO_CONVERSION);
    checkReadFromMemoryMatchesFile<RGBColor>(filename, "png", image::EImageColorSpace::NO_CONVERSION);
    checkReadFromMemoryMatchesFile<unsigned char>(filename, "png", image::EImageColorSpace::NO_CONVERSION);

    const std::string synthetic = string(THIS_SOURCE_DIR) + "/image_test/synthetic.png";
    checkReadFromMemoryMatchesFile<RGBAColor>(synthetic, "png", image::EImageColorSpace::SRGB);
    checkReadFromMemoryMatchesFile<RGBfColor>(synthetic, "png", image::EImageColorSpace::LINEAR);
}

BOOST_AUTO_TEST_CASE(read_from_memory_jpg)
{
    const std::string filename = string(THIS_SOURCE_DIR) + "/image_test/two_pixels_color.jpg";
    checkReadFromMemoryMatchesFile<RGBColor>(filename, "jpg", image::EImageColorSpace::NO_CONVERSION);
}

BOOST_AUTO_TEST_CASE(read_from_memory_invalid)
{
    const std::string garbage = "this is not an image";
    Image<RGBAColor> image;
    BOOST_CHECK_THROW(readImageFromMemory(garbage.data(), garbage.size(), "png", image, image::EImageColorSpace::SRGB), std::exception);
    BOOST_CHECK_THROW(readImageFromMemory(nullptr, 0, "png", image, image::EImageColorSpace::SRGB), std::exception);
}

/**
 * @brief Read an image with an output size.
 */
template<typename T>
static Image<T> readWithOutputSize(const std::string& filename, image::EImageColorSpace colorSpace, int outputWidth, int outputHeight)
{
    image::ImageReadOptions options(colorSpace);
    options.outputWidth = outputWidth;
    options.outputHeight = outputHeight;
    Image<T> image;
    BOOST_REQUIRE_NO_THROW(readImage(filename, image, options));
    return image;
}

BOOST_AUTO_TEST_CASE(read_with_output_size)
{
    // 300 x 120 image of a single color: resizing keeps it.
    const RGBColor color(200, 100, 50);
    Image<RGBColor> source(300, 120, true, color);
    const std::string filename = "test_output_size.png";
    BOOST_REQUIRE_NO_THROW(writeImage(filename, source, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::NO_CONVERSION)));

    const auto checkSize = [](const auto& image, int width, int height) {
        BOOST_CHECK_EQUAL(image.width(), width);
        BOOST_CHECK_EQUAL(image.height(), height);
    };

    // 8-bit path
    checkSize(readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, 0, 0), 300, 120);
    checkSize(readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, -1, -1), 300, 120);
    checkSize(readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, 100, 0), 100, 40);
    checkSize(readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, 0, 30), 75, 30);
    checkSize(readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, 50, 50), 50, 50);
    checkSize(readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, 7, 0), 7, 3);  // 2.8 rounded

    // Scale, used only when both sizes are <= 0
    const auto readWithScale = [&filename](double scale, int outputWidth) {
        image::ImageReadOptions options(image::EImageColorSpace::NO_CONVERSION);
        options.outputWidth = outputWidth;
        options.scale = scale;
        Image<RGBColor> image;
        BOOST_REQUIRE_NO_THROW(readImage(filename, image, options));
        return image;
    };
    checkSize(readWithScale(0.5, 0), 150, 60);
    checkSize(readWithScale(0.25, -1), 75, 30);
    checkSize(readWithScale(2.0, 0), 600, 240);
    checkSize(readWithScale(0.001, 0), 1, 1);  // at least 1 pixel
    checkSize(readWithScale(1.0, 0), 300, 120);
    checkSize(readWithScale(0.0, 0), 300, 120);
    checkSize(readWithScale(-0.5, 0), 300, 120);
    checkSize(readWithScale(0.5, 100), 100, 40);  // ignored with an output width

    const Image<RGBColor> small = readWithOutputSize<RGBColor>(filename, image::EImageColorSpace::NO_CONVERSION, 20, 0);
    checkSize(small, 20, 8);
    for (int y = 0; y < small.height(); ++y)
    {
        for (int x = 0; x < small.width(); ++x)
        {
            BOOST_CHECK_LE(std::abs(int(small(y, x).r()) - int(color.r())), 1);
            BOOST_CHECK_LE(std::abs(int(small(y, x).g()) - int(color.g())), 1);
            BOOST_CHECK_LE(std::abs(int(small(y, x).b()) - int(color.b())), 1);
        }
    }

    // Float output read directly, with a color conversion from sRGB
    image::ImageReadOptions srgbToLinear(image::EImageColorSpace::LINEAR, image::EImageColorSpace::SRGB);
    Image<RGBfColor> linearFull;
    BOOST_REQUIRE_NO_THROW(readImage(filename, linearFull, srgbToLinear));
    BOOST_CHECK_LT(linearFull(0, 0).g(), 100.f / 255.f * 0.5f);  // converted
    srgbToLinear.outputHeight = 12;
    Image<RGBfColor> linear;
    BOOST_REQUIRE_NO_THROW(readImage(filename, linear, srgbToLinear));
    checkSize(linear, 30, 12);
    BOOST_CHECK_CLOSE(linear(5, 10).r(), linearFull(0, 0).r(), 1.0);
    BOOST_CHECK_CLOSE(linear(5, 10).g(), linearFull(0, 0).g(), 1.0);
    BOOST_CHECK_CLOSE(linear(5, 10).b(), linearFull(0, 0).b(), 1.0);

    // Grayscale
    checkSize(readWithOutputSize<float>(filename, image::EImageColorSpace::LINEAR, 150, 0), 150, 60);

    // From memory
    const std::vector<char> bytes = readFileBytes(filename);
    BOOST_REQUIRE(!bytes.empty());
    image::ImageReadOptions options(image::EImageColorSpace::SRGB);
    options.outputWidth = 60;
    Image<RGBAColor> fromMemory;
    BOOST_REQUIRE_NO_THROW(readImageFromMemory(bytes.data(), bytes.size(), "png", fromMemory, options));
    checkSize(fromMemory, 60, 24);

    remove(filename.c_str());
}

BOOST_AUTO_TEST_CASE(read_with_output_size_large_reduction)
{
    // Horizontal and vertical gradients: a large reduction uses a box pre-reduction, that must stay close
    // to a direct filtered resize.
    const int width = 640;
    const int height = 256;
    Image<RGBfColor> source(width, height);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            source(y, x) = RGBfColor(float(x) / width, float(y) / height, 0.5f);
    const std::string filename = "test_output_size_reduction.exr";
    BOOST_REQUIRE_NO_THROW(writeImage(filename, source, image::ImageWriteOptions().toColorSpace(image::EImageColorSpace::LINEAR)));

    const Image<RGBfColor> resized = readWithOutputSize<RGBfColor>(filename, image::EImageColorSpace::LINEAR, 40, 0);
    BOOST_REQUIRE_EQUAL(resized.width(), 40);
    BOOST_REQUIRE_EQUAL(resized.height(), 16);

    Image<RGBfColor> full;
    BOOST_REQUIRE_NO_THROW(readImage(filename, full, image::EImageColorSpace::LINEAR));
    const oiio::ImageBuf fullBuf(oiio::ImageSpec(width, height, 3, oiio::TypeDesc::FLOAT), full.data());
    oiio::ImageBuf referenceBuf(oiio::ImageSpec(40, 16, 3, oiio::TypeDesc::FLOAT));
    BOOST_REQUIRE(oiio::ImageBufAlgo::resize(referenceBuf, fullBuf));

    double error = 0.0;
    for (int y = 0; y < 16; ++y)
    {
        for (int x = 0; x < 40; ++x)
        {
            float reference[3];
            referenceBuf.getpixel(x, y, reference);
            for (int c = 0; c < 3; ++c)
                error += std::abs(resized(y, x)(c) - reference[c]);
        }
    }
    BOOST_CHECK_LT(error / (40 * 16 * 3), 0.01);

    remove(filename.c_str());
}
