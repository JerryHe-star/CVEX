// vision_tests 的子命令入口声明。
//
// 每个函数保持 `(argc, argv)` 形式，argv[0] 为子命令名；
// 具体参数由各子命令自行解析（与原来的独立工具命令行兼容）。
#pragma once

int runPhotometricStereoCli(int argc, char** argv); // ps
int runDffCli(int argc, char** argv);               // dff
int runDerivCli(int argc, char** argv);             // deriv
int runMorphCli(int argc, char** argv);             // morph
int runCoreTypesCli(int argc, char** argv);         // types / core
int runRegionCli(int argc, char** argv);            // region
int runSimpleOpsTest(int argc, char** argv);        // simple（25 个简单算子）
int runImageBitwiseTest(int argc, char** argv);     // bitwise（Filters/Bit）
int runImageArithTest(int argc, char** argv);       // arithmetic（Filters/Arithmetic）
int runImageEnhanceTest(int argc, char** argv);     // enhance（Enhancement/Edge/mirror）
int runImageAccessTest(int argc, char** argv);       // imageops（Image/Creation/Access/Format）
int runRegionCreateTest(int argc, char** argv);      // regioncreate（Regions/Creation/Access）
int runXldAccessTest(int argc, char** argv);         // xldaccess（XLD Access/点云特征）
int runXldCreationTest(int argc, char** argv);       // xldcreate（XLD Creation/属性访问）
int runXldShapeTest(int argc, char** argv);          // xldshape（XLD 形状特征）
int runXldRegionPaintTest(int argc, char** argv);    // xldregion（圆/区域转换/paint）
int runRegionFeatureOpsTest(int argc, char** argv);  // regionfeature（独立区域特征）
int runHomMat2dTest(int argc, char** argv);          // transforms（hom_mat2d）
int runGeometryOpsTest(int argc, char** argv);       // geometryops（点/线/线段/椭圆）
int runImageFeaturesTest(int argc, char** argv);     // imagefeatures（灰度特征/曲面/region_to_mean）
int runSmoothingTest(int argc, char** argv);         // smoothing（median/rank/mean/sigma/eliminate_sp）
int runRegionContourDistanceTest(int argc, char** argv); // distancerc（region/contour 几何距离）
int runXldPointMomentsTest(int argc, char** argv);   // xldpoint（XLD 点/矩特征）
int runRegionMiscTest(int argc, char** argv);        // regionmisc（Region 索引/游程/直径）
int runSegmentationOpsTest(int argc, char** argv);   // segmentation（local extrema/plateaus/zero crossing）
int runXldTransformTest(int argc, char** argv);      // xldtransform（XLD affine/projective/close/clip）
int runImageStatFiltersTest(int argc, char** argv);  // imagestat（highpass/deviation/entropy/lut_trans）
int runGeometryIntersectionsTest(int argc, char** argv); // geomintersect（圆/线段/矩形交集）
int runGrayvalInterpolationTest(int argc, char** argv); // grayval（亚像素灰度访问）
int runVarThresholdTest(int argc, char** argv);         // varthreshold
int runEdgeDirectionTest(int argc, char** argv);        // prewittdir（prewitt_dir/highpass uint2）
int runFitSurfaceTest(int argc, char** argv);           // fitsurface
int runContourIntersectionsTest(int argc, char** argv);// contourint
int runGrayFeaturesTest(int argc, char** argv);         // grayfeatures
int runCoocTest(int argc, char** argv);                 // cooc
int runXldMoreFeaturesTest(int argc, char** argv);      // xldmore
int runXldMomentsAnyTest(int argc, char** argv);        // xldmoments
int runVectorTransformsTest(int argc, char** argv);     // vectortrans
int runProjectiveTransformsTest(int argc, char** argv); // projective
int runSimpleFilterOpsTest(int argc, char** argv);       // simplefilters
int runImageTransformsTest(int argc, char** argv);       // imgtransforms
int runAffineImageTest(int argc, char** argv);           // affineimage
int runRectangularityXldTest(int argc, char** argv);      // rectxld
int runEllipseDistTest(int argc, char** argv);            // ellipsedist
int runEllipseContourDistTest(int argc, char** argv);      // ellipsecontourdist
int runZeroCrossingTest(int argc, char** argv);            // zerocrossing
int runClipRegionTest(int argc, char** argv);              // clipregion
int runSortContoursTest(int argc, char** argv);            // sortcontours
int runClipContoursTest(int argc, char** argv);            // clipcontours
int runProjectiveImageTest(int argc, char** argv);         // projectiveimage
int runPolarImageTest(int argc, char** argv);              // polarimage
int runCropContoursTest(int argc, char** argv);            // cropcontours
int runRegionTransformsTest(int argc, char** argv);        // regiontransforms
int runRegionMoreTest(int argc, char** argv);              // regionmore
int runRegionMore2Test(int argc, char** argv);             // regionmore2
int runRegionTestsTest(int argc, char** argv);             // regiontests
int runHammingDistanceTest(int argc, char** argv);         // hammingdistance
int runGetPolygonXldTest(int argc, char** argv);           // getpolygonxld
int runLocalThresholdTest(int argc, char** argv);          // localthreshold
int runHomMat3dProjectTest(int argc, char** argv);         // hommat3dproject
int runDualThresholdTest(int argc, char** argv);           // dualthreshold
int runCheckDifferenceTest(int argc, char** argv);         // checkdifference
int runConvolImageTest(int argc, char** argv);             // convolimage
int runGenRegionHlineTest(int argc, char** argv);          // genregionhline
int runGetRegionPolygonTest(int argc, char** argv);        // getregionpolygon
int runGrayRangeRectTest(int argc, char** argv);           // grayrangerect
int runFindNeighborsTest(int argc, char** argv);           // findneighbors
int runSpatialRelationTest(int argc, char** argv);         // spatialrelation
int runSelectRegionSpatialTest(int argc, char** argv);     // selectregionspatial
int runTopBottomHatTest(int argc, char** argv);            // topbottomhat
int runGenCircleSectorTest(int argc, char** argv);         // gencirclesector
int runMidrangeImageTest(int argc, char** argv);           // midrangeimage
int runTrimmedMeanTest(int argc, char** argv);             // trimmedmean
int runEliminateMinMaxTest(int argc, char** argv);         // eliminateminmax
int runGrayHatTest(int argc, char** argv);                 // grayhat
int runMedianSeparateTest(int argc, char** argv);          // medianseparate
int runRankImageTest(int argc, char** argv);               // rankimage
int runGetRegionChainTest(int argc, char** argv);          // getregionchain
int runDistanceRrMinTest(int argc, char** argv);           // distancerrmin
int runDistanceRrMinDilTest(int argc, char** argv);        // distancerrrmindil
int runErosion2Test(int argc, char** argv);                // erosion2
int runMinkowskiTest(int argc, char** argv);               // minkowski
int runCharThresholdTest(int argc, char** argv);           // charthreshold
int runHistoToThreshTest(int argc, char** argv);           // histotothresh
int runInfoSmoothTest(int argc, char** argv);              // infosmooth
int runBinThresholdTest(int argc, char** argv);            // binthreshold
int runGrayShapeOpsTest(int argc, char** argv);            // grayshapeops
int runDualRankTest(int argc, char** argv);                // dualrank
int runHisto2dimTest(int argc, char** argv);               // histo2dim
int runExpandDomainGrayTest(int argc, char** argv);        // expanddomaingray
int runMonotonyTest(int argc, char** argv);                // monotony
int runReadGraySeTest(int argc, char** argv);              // readgrayse
int runPolarContourTest(int argc, char** argv);            // polarcontour
int runPolarContourInvTest(int argc, char** argv);         // polarcontourinv
int runPaintGrayTest(int argc, char** argv);               // paintgray
int runMetrologyTest(int argc, char** argv);        // metrology（2D Metrology）
int regionOps2GoldenTest();                          // region 子命令内部调用
int regionContourGoldenTest();                       // region 子命令内部调用
