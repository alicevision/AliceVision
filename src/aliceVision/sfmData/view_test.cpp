#include <aliceVision/sfmData/View.hpp>

#define BOOST_TEST_MODULE view

#include <boost/test/unit_test.hpp>

using namespace aliceVision;

BOOST_AUTO_TEST_CASE(View_Metadata)
{
    {
        sfmData::View view;

        view.getImage().addMetadata("key", "value");
        view.getImage().addMetadata("exif/2/FocalLength", "50");

        BOOST_CHECK(view.getImage().hasMetadata({"key"}));
        BOOST_CHECK_EQUAL(view.getImage().getMetadata({"key"}), "value");

        BOOST_CHECK(view.getImage().hasMetadata({"FocalLength"}));
        BOOST_CHECK_EQUAL(view.getImage().getMetadata({"FocalLength"}), "50");

        BOOST_CHECK(!view.getImage().hasMetadata({"DoesNotExist"}));
        BOOST_CHECK_EQUAL(view.getImage().getMetadata({"DoesNotExist"}), "");

        BOOST_CHECK_EQUAL(view.getImage().getMetadataFocalLength(), 50.0);
    }

    {
        sfmData::View view;

        view.getImage().addMetadata("Exif:FocalLength", "50");

        BOOST_CHECK(view.getImage().hasMetadata({"FocalLength"}));
        BOOST_CHECK_EQUAL(view.getImage().getMetadata({"focalLength"}), "50");

        BOOST_CHECK_EQUAL(view.getImage().getMetadataFocalLength(), 50.0);
    }

    {
        sfmData::View view;

        view.getImage().addMetadata("test:FOCALLENGTH", "50/10");

        BOOST_CHECK(view.getImage().hasMetadata({"FocalLength"}));
        BOOST_CHECK_EQUAL(view.getImage().getMetadata({"focalLength"}), "50/10");

        BOOST_CHECK_EQUAL(view.getImage().getMetadataFocalLength(), 5.0);
    }

    {
        sfmData::View view;

        BOOST_CHECK_THROW(view.getImage().getGpsPositionFromMetadata(), std::out_of_range);

        for (const auto& t : sfmData::GPSExifTags::all())
        {
            BOOST_CHECK(!view.getImage().hasGpsMetadata());
            view.getImage().addMetadata(t, "100.6");
        }
        BOOST_CHECK(view.getImage().hasGpsMetadata());
    }
}

BOOST_AUTO_TEST_CASE(View_FocalLengthIn35mm)
{
    {
        sfmData::View view;
        view.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "26");
        BOOST_CHECK_EQUAL(view.getImage().getMetadataFocalLengthIn35mm(), 26.0);
    }
    {
        sfmData::View view;
        view.getImage().addMetadata("LensZoom35mmStillCameraEquivalent", "0.05");
        BOOST_CHECK_CLOSE(view.getImage().getMetadataFocalLengthIn35mm(), 50.0, 1e-9);
    }
    {
        sfmData::View view;
        BOOST_CHECK_EQUAL(view.getImage().getMetadataFocalLengthIn35mm(), -1.0);
    }
    {
        sfmData::View view;
        view.getImage().addMetadata("FocalLengthIn35mmFilm", "0");
        BOOST_CHECK_EQUAL(view.getImage().getMetadataFocalLengthIn35mm(), 0.0);
    }
}

BOOST_AUTO_TEST_CASE(View_SonyEffectiveSize)
{
    sfmData::View view;
    view.getImage().addMetadata("ImageSensorEffectiveWidth", "23500");
    view.getImage().addMetadata("ImageSensorEffectiveHeight", "15600");
    BOOST_CHECK_EQUAL(view.getImage().getMetadataSensorEffectiveWidth(), 23500.0);
    BOOST_CHECK_EQUAL(view.getImage().getMetadataSensorEffectiveHeight(), 15600.0);

    sfmData::View trailingSpace;
    trailingSpace.getImage().addMetadata("ImageSensorEffectiveHeight ", "15600");
    BOOST_CHECK_EQUAL(trailingSpace.getImage().getMetadataSensorEffectiveHeight(), 15600.0);
}

BOOST_AUTO_TEST_CASE(View_GarbageIsMissing)
{
    sfmData::View view;
    view.getImage().addMetadata("PixelAspectRatio", "abc");
    view.getImage().addMetadata("PixelXDimension", "abc");
    view.getImage().addMetadata("PixelYDimension", "abc");
    BOOST_CHECK_NO_THROW(view.getImage().getMetadataPixelAspectRatio());
    BOOST_CHECK_NO_THROW(view.getImage().getMetadataPixelXDimension());
    BOOST_CHECK_NO_THROW(view.getImage().getMetadataPixelYDimension());
    BOOST_CHECK_EQUAL(view.getImage().getMetadataPixelAspectRatio(), -1.0);
    BOOST_CHECK_EQUAL(view.getImage().getMetadataPixelXDimension(), -1);
    BOOST_CHECK_EQUAL(view.getImage().getMetadataPixelYDimension(), -1);

    sfmData::View good;
    good.getImage().addMetadata("Exif:PixelXDimension", "4000");
    good.getImage().addMetadata("PixelAspectRatio", "2");
    BOOST_CHECK_EQUAL(good.getImage().getMetadataPixelXDimension(), 4000);
    BOOST_CHECK_EQUAL(good.getImage().getMetadataPixelAspectRatio(), 2.0);
}
