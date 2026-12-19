// vision_tests：视觉库（vision_core）的测试程序入口。
//
// 所有测试都只链接 vision_core，不依赖 HALCON；按 HALCON 分类提供子命令：
//   ps     photometric_stereo            （3D Reconstruction）
//   dff    depth_from_focus              （3D Reconstruction）
//   deriv  derivate_gauss / derivate_vector_field（Filters）
//   morph  morphology 算子               （Morphology）
#include "test_cli.h"
#include "bench_cli.h"

#include <cstdio>
#include <cstring>
#include <string>

namespace {

void usage()
{
    std::printf(
        "vision_tests <command> [options]\n"
        "\n"
        "  ps        photometric_stereo (3D Reconstruction)\n"
        "  dff       depth_from_focus (3D Reconstruction)\n"
        "  deriv     derivate_gauss / derivate_vector_field (Filters)\n"
        "  morph     morphology operators (Morphology)\n"
        "  types     core data structures: Region / Image / XldCont\n"
        "  region    region primitives + shape_trans\n"
        "  simple    simple operator batch (25 ops) vs HALCON goldens\n"
        "  bitwise   Filters/Bit operators vs HALCON goldens\n"
        "  arithmetic Filters/Arithmetic operators vs HALCON goldens\n"
        "  enhance   Filters/Enhancement + fixed-kernel edges + mirror\n"
        "  imageops  Image creation/access/format operators\n"
        "  regioncreate Regions creation + access operators\n"
        "  xldaccess XLD access + point-cloud features\n"
        "  xldcreate XLD creation + attribute access\n"
        "  xldshape  XLD shape features\n"
        "  xldregion circle contour + region conversion + paint\n"
        "  regionfeature standalone region feature operators\n"
        "  transforms hom_mat2d operations\n"
        "  geometryops point/line/segment/ellipse geometry\n"
        "  imagefeatures gray features / surface generation / region_to_mean\n"
        "  smoothing median/rank/mean/sigma/eliminate_sp rectangular filters\n"
        "  distancerc region/contour geometric distances\n"
        "  xldpoint XLD moments and point-in-contour tests\n"
        "  regionmisc region index/runlength/diameter features\n"
        "  segmentation local extrema/plateaus/lowlands/zero crossing\n"
        "  xldtransform XLD affine/projective/close/clip\n"
        "  imagestat highpass/deviation/entropy/lut_trans\n"
        "  geomintersect line/segment/circle/rectangle intersections\n"
        "  grayval sub-pixel gray value access\n"
        "  varthreshold var_threshold\n"
        "  prewittdir prewitt_dir and highpass uint2\n"
        "  fitsurface fit_surface_first_order/second_order\n"
        "  contourint intersection_*_contour_xld\n"
        "  grayfeatures gray_features/select_gray\n"
        "  cooc      gen_cooc_matrix/cooc_feature_image/cooc_feature_matrix\n"
        "  xldmore   get_contour_angle_xld/get_regress_params_xld/dist_rectangle2...\n"
        "  xldmoments moments_any_xld/moments_any_points_xld\n"
        "  vectortrans vector_angle_to_rigid/vector_to_rigid/...\n"
        "  projective vector_to_proj_hom_mat2d/projective_trans_*\n"
        "  simplefilters fill_interlace/eliminate_min_max\n"
        "  imgtransforms zoom_image_size/rotate_image\n"
        "  affineimage affine_trans_image/affine_trans_image_size\n"
        "  rectxld    rectangularity_xld\n"
        "  ellipsedist dist_ellipse_contour_points_xld\n"
        "  ellipsecontourdist dist_ellipse_contour_xld\n"
        "  zerocrossing zero_crossing\n"
        "  clipregion clip_region/clip_region_rel\n"
        "  sortcontours sort_contours_xld\n"
        "  clipcontours clip_contours_xld\n"
        "  projectiveimage projective_trans_image/projective_trans_image_size\n"
        "  polarimage polar_trans_image_ext/polar_trans_image_inv\n"
        "  cropcontours crop_contours_xld\n"
        "  regiontransforms mirror_region/move_region/transpose_region\n"
        "  regionmore zoom_region/remove_noise_region/test_region_point\n"
        "  regionmore2 eliminate_runs/affine_trans_region\n"
        "  regiontests test_equal_region/test_subset_region\n"
        "  hammingdistance hamming_distance/hamming_distance_norm\n"
        "  getpolygonxld get_polygon_xld/get_lines_xld\n"
        "  localthreshold local_threshold\n"
        "  hommat3dproject hom_mat3d_project\n"
        "  dualthreshold dual_threshold\n"
        "  checkdifference check_difference\n"
        "  convolimage convol_image\n"
        "  genregionhline gen_region_hline\n"
        "  getregionpolygon get_region_polygon\n"
        "  grayrangerect gray_range_rect\n"
        "  findneighbors find_neighbors\n"
        "  spatialrelation spatial_relation\n"
        "  selectregionspatial select_region_spatial\n"
        "  topbottomhat top_hat/bottom_hat\n"
        "  gencirclesector gen_circle_sector\n"
        "  midrangeimage midrange_image\n"
        "  trimmedmean trimmed_mean\n"
        "  eliminateminmax eliminate_min_max\n"
        "  grayhat gray_tophat/gray_bothat\n"
        "  medianseparate median_separate\n"
        "  rankimage rank_image\n"
        "  getregionchain get_region_chain\n"
        "  distancerrmin distance_rr_min\n"
        "  distancerrrmindil distance_rr_min_dil\n"
        "  erosion2 erosion2/dilation2\n"
        "  minkowski minkowski_add1/add2/sub1/sub2\n"
        "  charthreshold char_threshold\n"
        "  histotothresh histo_to_thresh\n"
        "  infosmooth info_smooth\n"
        "  binthreshold bin_threshold\n"
        "  grayshapeops gray_erosion/dilation/opening/closing_shape\n"
        "  dualrank dual_rank\n"
        "  histo2dim histo_2dim\n"
        "  expanddomaingray expand_domain_gray\n"
        "  monotony monotony\n"
        "  readgrayse read_gray_se\n"
        "  polarcontour polar_trans_contour_xld\n"
        "  polarcontourinv polar_trans_contour_xld_inv\n"
        "  paintgray paint_gray/overpaint_gray\n"
        "  selftest  same as `morph --selftest`\n"
        "\n"
        "Run `vision_tests <command>` without options for command help.\n"
        "Outputs are PSR1 / PNG / text; no HALCON runtime is required.\n");
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        usage();
        return 2;
    }

    const std::string cmd = argv[1];
    if (cmd == "ps" || cmd == "photometric_stereo")
        return runPhotometricStereoCli(argc - 1, argv + 1);
    if (cmd == "dff" || cmd == "depth_from_focus")
        return runDffCli(argc - 1, argv + 1);
    if (cmd == "deriv" || cmd == "derivatives")
        return runDerivCli(argc - 1, argv + 1);
    if (cmd == "morph" || cmd == "morphology")
        return runMorphCli(argc - 1, argv + 1);
    if (cmd == "types" || cmd == "core")
        return runCoreTypesCli(argc - 1, argv + 1);
    if (cmd == "region" || cmd == "shape_trans")
        return runRegionCli(argc - 1, argv + 1);
    if (cmd == "simple")
        return runSimpleOpsTest(argc - 1, argv + 1);
    if (cmd == "bitwise")
        return runImageBitwiseTest(argc - 1, argv + 1);
    if (cmd == "arithmetic")
        return runImageArithTest(argc - 1, argv + 1);
    if (cmd == "enhance")
        return runImageEnhanceTest(argc - 1, argv + 1);
    if (cmd == "imageops")
        return runImageAccessTest(argc - 1, argv + 1);
    if (cmd == "regioncreate")
        return runRegionCreateTest(argc - 1, argv + 1);
    if (cmd == "xldaccess")
        return runXldAccessTest(argc - 1, argv + 1);
    if (cmd == "xldcreate")
        return runXldCreationTest(argc - 1, argv + 1);
    if (cmd == "xldshape")
        return runXldShapeTest(argc - 1, argv + 1);
    if (cmd == "xldregion")
        return runXldRegionPaintTest(argc - 1, argv + 1);
    if (cmd == "regionfeature")
        return runRegionFeatureOpsTest(argc - 1, argv + 1);
    if (cmd == "transforms")
        return runHomMat2dTest(argc - 1, argv + 1);
    if (cmd == "geometryops")
        return runGeometryOpsTest(argc - 1, argv + 1);
    if (cmd == "imagefeatures")
        return runImageFeaturesTest(argc - 1, argv + 1);
    if (cmd == "smoothing")
        return runSmoothingTest(argc - 1, argv + 1);
    if (cmd == "distancerc")
        return runRegionContourDistanceTest(argc - 1, argv + 1);
    if (cmd == "xldpoint")
        return runXldPointMomentsTest(argc - 1, argv + 1);
    if (cmd == "regionmisc")
        return runRegionMiscTest(argc - 1, argv + 1);
    if (cmd == "segmentation")
        return runSegmentationOpsTest(argc - 1, argv + 1);
    if (cmd == "xldtransform")
        return runXldTransformTest(argc - 1, argv + 1);
    if (cmd == "imagestat")
        return runImageStatFiltersTest(argc - 1, argv + 1);
    if (cmd == "geomintersect")
        return runGeometryIntersectionsTest(argc - 1, argv + 1);
    if (cmd == "grayval")
        return runGrayvalInterpolationTest(argc - 1, argv + 1);
    if (cmd == "varthreshold")
        return runVarThresholdTest(argc - 1, argv + 1);
    if (cmd == "prewittdir")
        return runEdgeDirectionTest(argc - 1, argv + 1);
    if (cmd == "fitsurface")
        return runFitSurfaceTest(argc - 1, argv + 1);
    if (cmd == "contourint")
        return runContourIntersectionsTest(argc - 1, argv + 1);
    if (cmd == "grayfeatures")
        return runGrayFeaturesTest(argc - 1, argv + 1);
    if (cmd == "cooc")
        return runCoocTest(argc - 1, argv + 1);
    if (cmd == "xldmore")
        return runXldMoreFeaturesTest(argc - 1, argv + 1);
    if (cmd == "xldmoments")
        return runXldMomentsAnyTest(argc - 1, argv + 1);
    if (cmd == "vectortrans")
        return runVectorTransformsTest(argc - 1, argv + 1);
    if (cmd == "projective")
        return runProjectiveTransformsTest(argc - 1, argv + 1);
    if (cmd == "simplefilters")
        return runSimpleFilterOpsTest(argc - 1, argv + 1);
    if (cmd == "imgtransforms")
        return runImageTransformsTest(argc - 1, argv + 1);
    if (cmd == "affineimage")
        return runAffineImageTest(argc - 1, argv + 1);
    if (cmd == "rectxld")
        return runRectangularityXldTest(argc - 1, argv + 1);
    if (cmd == "ellipsedist")
        return runEllipseDistTest(argc - 1, argv + 1);
    if (cmd == "ellipsecontourdist")
        return runEllipseContourDistTest(argc - 1, argv + 1);
    if (cmd == "zerocrossing")
        return runZeroCrossingTest(argc - 1, argv + 1);
    if (cmd == "clipregion")
        return runClipRegionTest(argc - 1, argv + 1);
    if (cmd == "sortcontours")
        return runSortContoursTest(argc - 1, argv + 1);
    if (cmd == "clipcontours")
        return runClipContoursTest(argc - 1, argv + 1);
    if (cmd == "projectiveimage")
        return runProjectiveImageTest(argc - 1, argv + 1);
    if (cmd == "polarimage")
        return runPolarImageTest(argc - 1, argv + 1);
    if (cmd == "cropcontours")
        return runCropContoursTest(argc - 1, argv + 1);
    if (cmd == "regiontransforms")
        return runRegionTransformsTest(argc - 1, argv + 1);
    if (cmd == "regionmore")
        return runRegionMoreTest(argc - 1, argv + 1);
    if (cmd == "regionmore2")
        return runRegionMore2Test(argc - 1, argv + 1);
    if (cmd == "regiontests")
        return runRegionTestsTest(argc - 1, argv + 1);
    if (cmd == "hammingdistance")
        return runHammingDistanceTest(argc - 1, argv + 1);
    if (cmd == "getpolygonxld")
        return runGetPolygonXldTest(argc - 1, argv + 1);
    if (cmd == "localthreshold")
        return runLocalThresholdTest(argc - 1, argv + 1);
    if (cmd == "hommat3dproject")
        return runHomMat3dProjectTest(argc - 1, argv + 1);
    if (cmd == "dualthreshold")
        return runDualThresholdTest(argc - 1, argv + 1);
    if (cmd == "checkdifference")
        return runCheckDifferenceTest(argc - 1, argv + 1);
    if (cmd == "convolimage")
        return runConvolImageTest(argc - 1, argv + 1);
    if (cmd == "genregionhline")
        return runGenRegionHlineTest(argc - 1, argv + 1);
    if (cmd == "getregionpolygon")
        return runGetRegionPolygonTest(argc - 1, argv + 1);
    if (cmd == "grayrangerect")
        return runGrayRangeRectTest(argc - 1, argv + 1);
    if (cmd == "findneighbors")
        return runFindNeighborsTest(argc - 1, argv + 1);
    if (cmd == "spatialrelation")
        return runSpatialRelationTest(argc - 1, argv + 1);
    if (cmd == "selectregionspatial")
        return runSelectRegionSpatialTest(argc - 1, argv + 1);
    if (cmd == "topbottomhat")
        return runTopBottomHatTest(argc - 1, argv + 1);
    if (cmd == "gencirclesector")
        return runGenCircleSectorTest(argc - 1, argv + 1);
    if (cmd == "midrangeimage")
        return runMidrangeImageTest(argc - 1, argv + 1);
    if (cmd == "trimmedmean")
        return runTrimmedMeanTest(argc - 1, argv + 1);
    if (cmd == "eliminateminmax")
        return runEliminateMinMaxTest(argc - 1, argv + 1);
    if (cmd == "grayhat")
        return runGrayHatTest(argc - 1, argv + 1);
    if (cmd == "medianseparate")
        return runMedianSeparateTest(argc - 1, argv + 1);
    if (cmd == "rankimage")
        return runRankImageTest(argc - 1, argv + 1);
    if (cmd == "getregionchain")
        return runGetRegionChainTest(argc - 1, argv + 1);
    if (cmd == "distancerrmin")
        return runDistanceRrMinTest(argc - 1, argv + 1);
    if (cmd == "distancerrrmindil")
        return runDistanceRrMinDilTest(argc - 1, argv + 1);
    if (cmd == "erosion2")
        return runErosion2Test(argc - 1, argv + 1);
    if (cmd == "minkowski")
        return runMinkowskiTest(argc - 1, argv + 1);
    if (cmd == "charthreshold")
        return runCharThresholdTest(argc - 1, argv + 1);
    if (cmd == "histotothresh")
        return runHistoToThreshTest(argc - 1, argv + 1);
    if (cmd == "infosmooth")
        return runInfoSmoothTest(argc - 1, argv + 1);
    if (cmd == "binthreshold")
        return runBinThresholdTest(argc - 1, argv + 1);
    if (cmd == "grayshapeops")
        return runGrayShapeOpsTest(argc - 1, argv + 1);
    if (cmd == "dualrank")
        return runDualRankTest(argc - 1, argv + 1);
    if (cmd == "histo2dim")
        return runHisto2dimTest(argc - 1, argv + 1);
    if (cmd == "expanddomaingray")
        return runExpandDomainGrayTest(argc - 1, argv + 1);
    if (cmd == "monotony")
        return runMonotonyTest(argc - 1, argv + 1);
    if (cmd == "readgrayse")
        return runReadGraySeTest(argc - 1, argv + 1);
    if (cmd == "polarcontour")
        return runPolarContourTest(argc - 1, argv + 1);
    if (cmd == "polarcontourinv")
        return runPolarContourInvTest(argc - 1, argv + 1);
    if (cmd == "paintgray")
        return runPaintGrayTest(argc - 1, argv + 1);
    if (cmd == "metrology")
        return runMetrologyTest(argc - 1, argv + 1);
    if (cmd == "bench")
        return runBenchCli(argc - 1, argv + 1);
    if (cmd == "selftest")
    {
        char name[] = "morph";
        char opt[] = "--selftest";
        char* args[] = {name, opt, nullptr};
        return runMorphCli(2, args);
    }

    std::fprintf(stderr, "unknown command: %s\n", cmd.c_str());
    usage();
    return 2;
}
