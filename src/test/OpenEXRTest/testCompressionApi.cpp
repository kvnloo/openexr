//
// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) Contributors to the OpenEXR Project.
//

// unset NDEBUG to make assert() operational in release mode.
#ifdef NDEBUG
#    undef NDEBUG
#endif

#include "ImfChannelList.h"
#include "ImfCompression.h"
#include "ImfCompressor.h"
#include "ImfFrameBuffer.h"
#include "ImfHeader.h"
#include "ImfInputFile.h"
#include "ImfIO.h"
#include "ImfTileDescriptionAttribute.h"
#include "openexr_compression.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <vector>

using namespace OPENEXR_IMF_NAMESPACE;
using namespace std;

// To run this test only:
// > cd build
// > ctest -R testCompressionApi

//
// A 16x16 HTJ2K UINT scanline file whose codestream carries an explicit NLT
// marker (Tnlt = 0, component 0, 32-bit unsigned).  Every sample is
// 0x12345678.  Decoding used to leave the destination line unwritten.
//
static const unsigned char kHtj2kUintNlt0[] = {
    0x76, 0x2f, 0x31, 0x01, 0x02, 0x00, 0x00, 0x00, 0x63, 0x68, 0x61, 0x6e,
    0x6e, 0x65, 0x6c, 0x73, 0x00, 0x63, 0x68, 0x6c, 0x69, 0x73, 0x74, 0x00,
    0x14, 0x00, 0x00, 0x00, 0x69, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x63, 0x6f, 0x6d, 0x70, 0x72, 0x65, 0x73, 0x73, 0x69, 0x6f, 0x6e, 0x00,
    0x63, 0x6f, 0x6d, 0x70, 0x72, 0x65, 0x73, 0x73, 0x69, 0x6f, 0x6e, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x0a, 0x64, 0x61, 0x74, 0x61, 0x57, 0x69, 0x6e,
    0x64, 0x6f, 0x77, 0x00, 0x62, 0x6f, 0x78, 0x32, 0x69, 0x00, 0x10, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x00,
    0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x64, 0x69, 0x73, 0x70, 0x6c, 0x61,
    0x79, 0x57, 0x69, 0x6e, 0x64, 0x6f, 0x77, 0x00, 0x62, 0x6f, 0x78, 0x32,
    0x69, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x6c, 0x69,
    0x6e, 0x65, 0x4f, 0x72, 0x64, 0x65, 0x72, 0x00, 0x6c, 0x69, 0x6e, 0x65,
    0x4f, 0x72, 0x64, 0x65, 0x72, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x70,
    0x69, 0x78, 0x65, 0x6c, 0x41, 0x73, 0x70, 0x65, 0x63, 0x74, 0x52, 0x61,
    0x74, 0x69, 0x6f, 0x00, 0x66, 0x6c, 0x6f, 0x61, 0x74, 0x00, 0x04, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e,
    0x57, 0x69, 0x6e, 0x64, 0x6f, 0x77, 0x43, 0x65, 0x6e, 0x74, 0x65, 0x72,
    0x00, 0x76, 0x32, 0x66, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x73, 0x63, 0x72, 0x65, 0x65, 0x6e, 0x57,
    0x69, 0x6e, 0x64, 0x6f, 0x77, 0x57, 0x69, 0x64, 0x74, 0x68, 0x00, 0x66,
    0x6c, 0x6f, 0x61, 0x74, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80,
    0x3f, 0x00, 0x1e, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x18, 0x01, 0x00, 0x00, 0x48, 0x54, 0x00, 0x00, 0x00, 0x04,
    0x00, 0x01, 0x00, 0x00, 0xff, 0x4f, 0xff, 0x51, 0x00, 0x29, 0xc2, 0x00,
    0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x10,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x1f, 0x01,
    0x01, 0xff, 0x50, 0x00, 0x08, 0x00, 0x02, 0x00, 0x00, 0x00, 0x15, 0xff,
    0x52, 0x00, 0x0c, 0x00, 0x02, 0x00, 0x01, 0x00, 0x05, 0x05, 0x03, 0x40,
    0x01, 0xff, 0x5c, 0x00, 0x13, 0x80, 0xf0, 0xf8, 0xf8, 0xf8, 0xf8, 0xf8,
    0xf8, 0xf8, 0xf8, 0xf8, 0xf8, 0xf8, 0xf8, 0xf0, 0xf0, 0xf0, 0xff, 0x64,
    0x00, 0x17, 0x00, 0x01, 0x4f, 0x70, 0x65, 0x6e, 0x4a, 0x50, 0x48, 0x20,
    0x56, 0x65, 0x72, 0x20, 0x30, 0x2e, 0x33, 0x32, 0x2e, 0x30, 0x2e, 0xff,
    0x55, 0x00, 0x28, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x0f, 0xff, 0x76, 0x00, 0x06, 0x00, 0x00, 0x1f,
    0x00, 0xff, 0x90, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00,
    0x06, 0xff, 0x93, 0xc0, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x0f, 0x53, 0x97,
    0xdb, 0x0d, 0x07, 0x74, 0x00, 0xff, 0x90, 0x00, 0x0a, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x0f, 0x01, 0x06, 0xff, 0x93, 0x00, 0xff, 0x90, 0x00, 0x0a,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x02, 0x06, 0xff, 0x93, 0x00, 0xff,
    0x90, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x03, 0x06, 0xff,
    0x93, 0x00, 0xff, 0x90, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f,
    0x04, 0x06, 0xff, 0x93, 0x00, 0xff, 0x90, 0x00, 0x0a, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x0f, 0x05, 0x06, 0xff, 0x93, 0x00, 0xff, 0xd9
};

class MemIStream : public IStream
{
public:
    MemIStream (const unsigned char* data, size_t size)
        : IStream ("memory"), _data (data), _size (size), _pos (0)
    {}
    bool read (char c[], int n) override
    {
        if (_pos + n > _size) throw IEX_NAMESPACE::InputExc ("read past end");
        memcpy (c, _data + _pos, n);
        _pos += n;
        return _pos < _size;
    }
    uint64_t tellg () override { return _pos; }
    void     seekg (uint64_t pos) override { _pos = pos; }

private:
    const unsigned char* _data;
    size_t               _size;
    size_t               _pos;
};

static void
testHtj2kUintExplicitNlt0 ()
{
    MemIStream in (kHtj2kUintNlt0, sizeof (kHtj2kUintNlt0));
    InputFile  file (in);

    uint32_t pixels[16 * 16];
    fill (begin (pixels), end (pixels), 0xdeadbeefu);

    FrameBuffer fb;
    fb.insert (
        "id",
        Slice (UINT, (char*) pixels, sizeof (uint32_t), 16 * sizeof (uint32_t)));
    file.setFrameBuffer (fb);
    file.readPixels (0, 15);

    for (uint32_t p: pixels)
        assert (p == 0x12345678u);
}

void
testCompressionApi (const string& tempDir)
{
    try
    {
        cout << "Testing compression API functions." << endl;

        // update this if you add a new compressor.
        string codecList = "none/rle/zips/zip/piz/pxr24/b44/b44a/dwaa/dwab/htj2k256/htj2k32/lj2k/zstd";

        int numMethods = static_cast<int> (NUM_COMPRESSION_METHODS);
        // update this if you add a new compressor.
        assert (numMethods == 14);

        for (int i = 0; i < numMethods; i++)
        {
            assert (isValidCompression (i) == true);

            Compression c = static_cast<Compression> (i);
            Compression id;
            string      name, desc;

            getCompressionNameFromId (c, name);
            assert (codecList.find (name) != string::npos);

            getCompressionIdFromName (name, id);
            assert (id >= NO_COMPRESSION && id < NUM_COMPRESSION_METHODS);
            assert (id == c);

            getCompressionDescriptionFromId (c, desc);
            assert (!desc.empty ());

            assert (isValidCompression (id) == true);

            assert (getCompressionNumScanlines (c) > 0);

            // update this if you add a new compressor.
            switch (c)
            {
                case NO_COMPRESSION:
                case RLE_COMPRESSION:
                case ZIPS_COMPRESSION:
                case ZIP_COMPRESSION:
                case PIZ_COMPRESSION:
                case ZSTD_COMPRESSION:
                case HTJ2K256_COMPRESSION:
                case HTJ2K32_COMPRESSION:
                    assert (isLossyCompression (c) == false);
                    break;

                default: assert (isLossyCompression (c) == true); break;
            }

            // update this if you add a new deep compressor.
            switch (c)
            {
                case NO_COMPRESSION:
                case RLE_COMPRESSION:
                case ZIPS_COMPRESSION:
                case ZSTD_COMPRESSION:
                    assert (isValidDeepCompression (c) == true);
                    break;

                default: assert (isValidDeepCompression (c) == false); break;
            }
        }

        string codecs;
        getCompressionNamesString ("/", codecs);
        assert (codecs == codecList);

        cout << "Testing Compressor instantiation" << endl;

        const int zstdLinesPerChunk = getCompressionNumScanlines (ZSTD_COMPRESSION);
        assert (zstdLinesPerChunk == exr_compression_lines_per_chunk (EXR_COMPRESSION_ZSTD));

        struct CompressorTestCase
        {
            Compression         compression;
            exr_compression_t   exrCompression;
            int                 expectedScanlines;
            bool                expectsCompressor;
        };

        CompressorTestCase testCases[] = {
            {NO_COMPRESSION,     EXR_COMPRESSION_NONE,    1,   false},
            {RLE_COMPRESSION,    EXR_COMPRESSION_RLE,     1,   true},
            {ZIPS_COMPRESSION,   EXR_COMPRESSION_ZIPS,    1,   true},
            {ZIP_COMPRESSION,    EXR_COMPRESSION_ZIP,     16,  true},
            {PIZ_COMPRESSION,    EXR_COMPRESSION_PIZ,     32,  true},
            {PXR24_COMPRESSION,  EXR_COMPRESSION_PXR24,   16,  true},
            {B44_COMPRESSION,    EXR_COMPRESSION_B44,     32,  true},
            {B44A_COMPRESSION,   EXR_COMPRESSION_B44A,    32,  true},
            {DWAA_COMPRESSION,   EXR_COMPRESSION_LAST_TYPE,    32,  true},
            {DWAB_COMPRESSION,   EXR_COMPRESSION_LAST_TYPE,   256, true},
            {HTJ2K256_COMPRESSION,  EXR_COMPRESSION_LAST_TYPE, 256, true},
            {HTJ2K32_COMPRESSION,   EXR_COMPRESSION_LAST_TYPE,  32, true},
            {LJ2K_COMPRESSION, EXR_COMPRESSION_LAST_TYPE, 256, true},
            {ZSTD_COMPRESSION,   EXR_COMPRESSION_ZSTD,    zstdLinesPerChunk, true},
        };

        const int    width           = 32;
        const int    height          = 32;
        const size_t maxScanLineSize = width * 3 * sizeof (uint16_t);

        for (const auto& tc : testCases)
        {
            Header hdr (width, height);
            hdr.compression () = tc.compression;
            hdr.channels ().insert ("R", Channel (HALF));
            hdr.channels ().insert ("G", Channel (HALF));
            hdr.channels ().insert ("B", Channel (HALF));

            std::unique_ptr<Compressor> comp (
                newCompressor (tc.compression, maxScanLineSize, hdr));

            if (tc.expectsCompressor)
            {
                assert (comp != nullptr);
                assert (comp->numScanLines () == tc.expectedScanlines);
                assert (comp->compressionType () == tc.exrCompression);
                int coreScanlines = exr_compression_lines_per_chunk (exr_compression_t(tc.compression));
                assert (coreScanlines == tc.expectedScanlines);

                const int chunkLines = std::min (height, comp->numScanLines ());
                const int chunkBytes =
                    static_cast<int> (chunkLines * maxScanLineSize);
                std::vector<char> inBuf (chunkBytes, 0);

                const char* compressedPtr  = nullptr;
                int         compressedSize = comp->compress (
                    inBuf.data (), chunkBytes, 0, compressedPtr);
                assert (compressedSize > 0);
                assert (compressedPtr != nullptr);

                std::vector<char> compressedCopy (
                    compressedPtr, compressedPtr + compressedSize);
                const char* uncompressedPtr  = nullptr;
                int         uncompressedSize = comp->uncompress (
                    compressedCopy.data (), compressedSize, 0, uncompressedPtr);
                assert (uncompressedSize == chunkBytes);
                assert (uncompressedPtr != nullptr);

                // Also verify the raw-chunk fallback path when packed_size == unpacked_size.
                uncompressedPtr  = nullptr;
                uncompressedSize = comp->uncompress (
                    inBuf.data (), chunkBytes, 0, uncompressedPtr);
                assert (uncompressedSize == chunkBytes);
                assert (uncompressedPtr != nullptr);

                if (tc.compression == HTJ2K256_COMPRESSION ||
                    tc.compression == HTJ2K32_COMPRESSION ||
                    tc.compression == LJ2K_COMPRESSION)
                {
                    comp->setStorageType (EXR_STORAGE_DEEP_SCANLINE);
                    comp->setExpectedSize (static_cast<size_t> (chunkBytes + 2));
                    bool threw = false;
                    try
                    {
                        comp->uncompress (
                            compressedCopy.data (),
                            compressedSize,
                            0,
                            uncompressedPtr);
                    }
                    catch (const std::exception&)
                    {
                        threw = true;
                    }
                    assert (threw);
                }

                Header tileHdr (width, height);
                tileHdr.compression () = tc.compression;
                tileHdr.channels ().insert ("R", Channel (HALF));
                tileHdr.channels ().insert ("G", Channel (HALF));
                tileHdr.channels ().insert ("B", Channel (HALF));
                tileHdr.setTileDescription (
                    TileDescription (width, height, ONE_LEVEL));

                std::unique_ptr<Compressor> tileComp (newTileCompressor (
                    tc.compression, maxScanLineSize, height, tileHdr));
                assert (tileComp != nullptr);

                const int tileBytes =
                    static_cast<int> (height * maxScanLineSize);
                std::vector<char>      tileInBuf (tileBytes, 0);
                IMATH_NAMESPACE::Box2i tileRange (
                    IMATH_NAMESPACE::V2i (0, 0),
                    IMATH_NAMESPACE::V2i (width - 1, height - 1));

                compressedPtr  = nullptr;
                compressedSize = tileComp->compressTile (
                    tileInBuf.data (), tileBytes, tileRange, compressedPtr);
                assert (compressedSize > 0);
                assert (compressedPtr != nullptr);

                compressedCopy.assign (
                    compressedPtr, compressedPtr + compressedSize);
                uncompressedPtr  = nullptr;
                uncompressedSize = tileComp->uncompressTile (
                    compressedCopy.data (),
                    compressedSize,
                    tileRange,
                    uncompressedPtr);
                assert (uncompressedSize == tileBytes);
                assert (uncompressedPtr != nullptr);
            }
            else
            {
                assert (comp == nullptr);
            }
        }

        testHtj2kUintExplicitNlt0 ();

        cout << "ok" << endl;
    }
    catch (const exception& e)
    {
        cerr << "ERROR -- caught exception: " << e.what () << endl;
        assert (false);
    }
}
