/** @file ConvexHullComputer.java
 *
 *e @author marco corvi
 * @date nov 2011
 *
 * @brief Cave3D  convex hull model computer
 * --------------------------------------------------------
 *  Copyright This software is distributed under GPL-3.0 or later
 *  See the file COPYING.
 * --------------------------------------------------------
 */
package com.topodroid.algo.cw;

import com.topodroid.TDX.TglParser;
import com.topodroid.TDX.GlModel;
import com.topodroid.TDX.Cave3DShot;
import com.topodroid.TDX.Cave3DStation;
import com.topodroid.TDX.TopoDroidApp;

import com.topodroid.util.TDLog;
import com.topodroid.util.TDAnalytics;

import java.util.List;
import java.util.Collections;
import java.util.ArrayList;
import java.util.Map;
import java.util.IdentityHashMap;

public class ConvexHullComputer
{
  TglParser mParser;
  List<Cave3DShot> mShots;
  ArrayList<CWConvexHull> mWalls;
  ArrayList<CWBorder> mBorders;

  /** cstr
   * @param parser    model parser
   * @param shots     model shots
   */
  public ConvexHullComputer( TglParser parser, List<Cave3DShot> shots )
  {
    mParser  = parser;
    mShots   = shots;
    mWalls   = new ArrayList< CWConvexHull >();
    mBorders = new ArrayList< CWBorder >();
  }

  // boolean hasWalls() { return mWalls != null; }

  /** @return the list of the convex-hulls
   */
  public ArrayList<CWConvexHull> getWalls()   { return mWalls; }

  /** @return the list of the borders
   */
  public ArrayList<CWBorder>     getBorders() { return mBorders; }

  /** @return the number of convex-hulls
   */
  public int getWallsSize()   { return mWalls.size(); }

  /** @return the number of borders
   */
  public int getBordersSize() { return mBorders.size(); }

  /** add an item to a station index (Danny Liberman)
   * @param <T>     item type
   * @param index   station index
   * @param station station
   * @param item    item to add
   */
  private static <T> void addToIndex(
          Map<Cave3DStation, List<T>> index,
          Cave3DStation station,
          T item
  ) {
    List<T> list = index.get(station);
    if (list == null) {
      list = new ArrayList<>();
      index.put(station, list);
    }
    list.add(item);
  }

  /** @return a station shot-list (or an empty collection) (Danny Liberman)
   * @param index    station index
   * @param station  station
   */
  private static List<Cave3DShot> getIndexedShots(
          Map<Cave3DStation, List<Cave3DShot>> index, Cave3DStation station)
  {
    List<Cave3DShot> list = index.get(station);
    return list == null ? Collections.emptyList() : list;
  }

  /** compute the walls model
   */
  public boolean computeWalls( )
  {
    TopoDroidApp.updateAnalytic( TDAnalytics.WALL_CW );
    // Index legs and splays by station to avoid repeated full-list scans. (Danny Liberman)
    // Use identity-based keys to preserve the original station comparisons (==).
    Map<Cave3DStation, List<Cave3DShot>> legsByStation = new IdentityHashMap<>();
    Map<Cave3DStation, List<Cave3DShot>> splaysByStation = new IdentityHashMap<>();
    for ( Cave3DShot shot : mParser.getShots() ) {
      addToIndex( legsByStation, shot.from_station, shot );
      // Avoid indexing self-loop legs twice.
      if ( shot.from_station != shot.to_station ) {
        addToIndex( legsByStation, shot.to_station, shot );
      }
    }
    for ( Cave3DShot splay : mParser.getSplays() ) {
      addToIndex( splaysByStation, splay.from_station, splay );
    }

    for ( Cave3DShot sh : mShots ) {
      Cave3DStation sf = sh.from_station;
      Cave3DStation st = sh.to_station;
      if ( sf != null && st != null ) {
	    // use the station index (Danny Liberman)
        ArrayList< Cave3DShot > legs1   = mParser.getLegsAt( sf, st, getIndexedShots( legsByStation, sf ) );
        ArrayList< Cave3DShot > legs2   = mParser.getLegsAt( st, sf, getIndexedShots( legsByStation, st ) );
        ArrayList< Cave3DShot > splays1 = new ArrayList<>( getIndexedShots( splaysByStation, sf ) );
        ArrayList< Cave3DShot > splays2 = new ArrayList<>( getIndexedShots( splaysByStation, st ) );
        // TDLog.v( "CW-Hull splays at " + sf.name + " " + splays1.size() + " at " + st.name + " " + splays2.size() );
        // if ( splays1.size() > 0 && splays2.size() > 0 )
        {
          try {
            CWConvexHull cw = new CWConvexHull( );
            cw.create( legs1, legs2, splays1, splays2, sf, st, GlModel.mAllSplay );
            // TODO make convex-concave hull
            mWalls.add( cw );
          } catch ( RuntimeException e ) {
            TDLog.e( "CW-Hull compute walls: " + e.getMessage() );
            return false;
          }
        }
      }
    }
    // TDLog.v( "CW-Hull done. split triangles " + GlModel.mSplitTriangles );

    // for ( CWConvexHull cv : mWalls ) cv.randomizePoints( 0.1f );
    if ( GlModel.mSplitTriangles ) {
      computeBorders();
    }
    return true;
  }

  /** build an index of walls by station (Danny Liberman)
   * @return the station index
   */
  private Map<Cave3DStation, List<Integer>> buildWallsByStation()
  {
    Map<Cave3DStation, List<Integer>> wallsByStation = new IdentityHashMap<>();

    for (int k = 0; k < mWalls.size(); ++k) {
      CWConvexHull cv = mWalls.get(k);
      addToIndex(wallsByStation, cv.mFrom, k);
      if (cv.mFrom != cv.mTo) {
        addToIndex(wallsByStation, cv.mTo, k);
      }
    }
    return wallsByStation;
  }

  /** compute borders between walls sharing a station
   */
  private void computeBorders()
  {
    Map<Cave3DStation, List<Integer>> wallsByStation = buildWallsByStation();

    // synchronized( paths_borders )
    {
      // TDLog.v( "CW-Hull borders. nr walls " + mWalls.size() );
      for (int k1 = 0; k1 < mWalls.size(); ++k1) {
        CWConvexHull cv1 = mWalls.get(k1);

        List<Integer> from = wallsByStation.get(cv1.mFrom);
        List<Integer> to = wallsByStation.get(cv1.mTo);

        int i = 0; int j = 0;

        while (i < from.size() || j < to.size()) {
          int a = i < from.size() ? from.get(i) : Integer.MAX_VALUE;
          int b = j < to.size() ? to.get(j) : Integer.MAX_VALUE;
          int k2 = Math.min(a, b);

          if (a == k2) ++i;
          if (b == k2) ++j;

          if (k2 <= k1) continue;

          CWConvexHull cv2 = mWalls.get(k2);

          CWBorder cwb = new CWBorder(cv1, cv2, 0.00001f);
          if (cwb.makeBorder()) {
            mBorders.add(cwb);
            cwb.splitCWTriangles();
          }
        }
      }
      // TDLog.v( "CW-Hull borders done, nr borders " + mBorders.size() );
    }
  }

  /** @return the estimate of the volume of the model
   */
  public double getVolume()
  {
    double vol = 0;
    for ( CWConvexHull cw : mWalls ) {
      vol += cw.getVolume();
    }
    for ( CWBorder cb : mBorders ) {
      vol -= cb.getVolume();
    }
    return vol / 6;
  }

}
