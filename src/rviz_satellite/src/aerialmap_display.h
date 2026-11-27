/* Copyright 2014 Gareth Cross

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License. */

#pragma once

#include <string>
#include <vector>

#include <boost/optional.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rviz_common/display.hpp>
#include <rviz_common/transformation/frame_transformer.hpp>
#include <QTimer>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/tf_frame_property.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/buffer.h>

#include <OgreMaterial.h>
#include <OgreVector3.h>

#include "coordinates.h"
#include "ogre_tile.h"
#include "position_reference.h"
#include "tile_cache_delay.h"

namespace Ogre
{
class ManualObject;
}

namespace rviz
{
using rviz_common::properties::EnumProperty;
using rviz_common::properties::FloatProperty;
using rviz_common::properties::IntProperty;
class PositionReferenceProperty;
using rviz_common::properties::Property;
using rviz_common::properties::RosTopicProperty;
using rviz_common::properties::StringProperty;
using rviz_common::properties::TfFrameProperty;

/**
 * @brief Whether the tiles should be transformed via an intermediate map frame,
 * or directly via a UTM frame.
 */
enum class MapTransformType
{
  VIA_MAP_FRAME,
  VIA_UTM_FRAME,
};

/**
 * @brief Displays a satellite map along the XY plane.
 */
class AerialMapDisplay : public rviz_common::Display
{
  Q_OBJECT
public:
  AerialMapDisplay();
  ~AerialMapDisplay() override;

  // Overrides from Display
  void reset() override;
  void update(float, float) override;

protected Q_SLOTS:
  void updateAlpha();
  void updateTopic();
  void updateDrawUnder();
  void updateTileUrl();
  void updateZoom();
  void updateBlocks();
  void updateMapTransformType();
  void updateMapFrame();
  void updateUtmFrame();
  void updateUtmZone();
  void updateXYReference();
  void updateZReference();
  void updateZOffset();

protected:
  // overrides from Display
  void onEnable() override;
  void onDisable() override;
  void onInitialize() override;

  virtual void subscribe();
  virtual void unsubscribe();

  /**
   * GPS topic callback
   */
  void navFixCallback(sensor_msgs::msg::NavSatFix::ConstSharedPtr const& msg);

  /**
   * Load images to cache (non-blocking)
   */
  void requestTileTextures();

  /**
   * Triggers texture update if the center-tile changed w.r.t. the current one.
   * Returns true if the tile has been actually updated.
   */
  bool updateCenterTile(sensor_msgs::msg::NavSatFix::ConstSharedPtr const& msg);

  /**
   * Generates the tile's render geometry and applies the requested textures
   */
  void assembleScene();

  /**
   * Triggers to (re-) assemble the scene
   */
  void triggerSceneAssembly();

  /**
   * Destroys the scene-object and all children and their textures, along with the center-tile memory
   */
  void clearAll();

  /**
   * Destroys the tile scene-objects
   */
  void destroyTileObjects();

  /**
   * Creates the tile scene-objects and their materials
   */
  void createTileObjects();

  /**
   * Transforms the tile objects into the reference (map/utm) frame.
   */
  void transformTileToReferenceFrame();

  /**
   * Transforms the tile objects into the UTM frame.
   */
  void transformTileToUtmFrame();

  /**
   * Transforms the tile objects into the map frame.
   */
  void transformTileToMapFrame();

  /**
   * Transforms the tile objects into the fixed frame.
   */
  void transformMapTileToFixedFrame();

  /**
   * Checks how may tiles were loaded successfully, and sets the status accordingly.
   */
  void checkRequestErrorRate();
  
  /**
   * Called periodically to update TF_FRAME position references. 
   */
  void tfReferencePeriodicUpdate();

  /**
   * Tile with associated Ogre data
   */
  struct MapObject
  {
    Ogre::ManualObject* object;
    Ogre::MaterialPtr material;

    MapObject(Ogre::ManualObject* o, Ogre::MaterialPtr m) : object(o), material(m)
    {
      assert(!material.isNull());
    }
  };

  /// the tile scene objects
  std::vector<MapObject> objects_;

  /// the subscriber for the NavSatFix topic
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr navsat_fix_sub_;
  rclcpp::Node::SharedPtr ros_node_;

  // properties
  RosTopicProperty* topic_property_;
  StringProperty* tile_url_property_;
  IntProperty* zoom_property_;
  IntProperty* blocks_property_;
  FloatProperty* alpha_property_;
  Property* draw_under_property_;
  EnumProperty* map_transform_type_property_;
  TfFrameProperty* map_frame_property_;
  TfFrameProperty* utm_frame_property_;
  IntProperty* utm_zone_property_;
  PositionReferenceProperty* xy_reference_property_;
  PositionReferenceProperty* z_reference_property_;
  FloatProperty* z_offset_property_;

  /// the alpha value of the tile's material
  float alpha_;
  /// determines which render queue to use
  bool draw_under_;
  /// the URL of the tile server to use
  std::string tile_url_;
  /// the zoom to use (Mercator)
  int zoom_;
  /// the number of tiles loaded in each direction around the center tile
  int blocks_;
  /// Whether the tiles should be transformed via an intermediate map frame, or directly via a UTM frame.
  MapTransformType map_transform_type_;
  /// the map frame, rigidly attached to the world with ENU convention - see https://www.ros.org/reps/rep-0105.html#map
  std::string map_frame_;
  /// the utm frame, representing a UTM coordinate frame in a chosen zone
  std::string utm_frame_;
  /// UTM zone to work in
  int utm_zone_;
  /// Type of XY position reference
  PositionReferenceType xy_reference_type_;
  /// XY position reference TF frame (if TF_FRAME type is used)
  std::string xy_reference_frame_;
  /// Type of Z position reference
  PositionReferenceType z_reference_type_;
  /// Z position reference TF frame (if TF_FRAME type is used)
  std::string z_reference_frame_;
  /// Offset of the tiles in Z axis (relative to map/utm)
  double z_offset_;

  // tile management
  /// whether we need to re-query and re-assemble the tiles
  bool dirty_{ false };
  /// the last NavSatFix message that lead to updating the tiles
  sensor_msgs::msg::NavSatFix::ConstSharedPtr ref_fix_{ nullptr };
  /// lat/lon of the reference position that lead to updating the tiles
  boost::optional<WGSCoordinate> ref_coords_;
  /// caches tile images, hashed by their fetch URL
  TileCacheDelay<OgreTile> tile_cache_;
  /// Last request()ed tile id (which is the center tile)
  boost::optional<TileId> center_tile_{ boost::none };
  /// translation of the center-tile w.r.t. the map/utm frame
  geometry_msgs::msg::PoseStamped center_tile_pose_;

  /// buffer for tf lookups not related to fixed-frame
  std::shared_ptr<rviz_common::transformation::FrameTransformer> tf_buffer_;
  
  /// timeout for periodic TF_FRAME reference update
  /// timer that updates the reference position when using TF_FRAME references
  QTimer tf_reference_update_timer_;
};

}  // namespace rviz
