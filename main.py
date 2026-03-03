"""
Autonomous Drone Dogfight - Main Entry Point

Runs the simulation and generates comprehensive visualizations:
  1. 3D trajectory plot (Blue vs Red flight paths)
  2. Top-down 2D engagement view
  3. Range vs Time plot
  4. FSM state timeline
  5. Control command history
  6. Kalman filter tracking accuracy

Usage:
    python main.py [--pattern PATTERN] [--speed SPEED] [--time TIME]
    
    Patterns: figure8, circle, random, straight, evasive
"""

import sys
import os
import argparse
import numpy as np
import matplotlib
matplotlib.use('TkAgg')  # Use TkAgg backend for interactive display
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch
from mpl_toolkits.mplot3d import Axes3D

# Add parent directory to path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.simulation import DogfightSimulation


def plot_results(results: dict, save_path: str = None):
    """
    Generate comprehensive visualization of the dogfight simulation.
    
    Args:
        results: Output from DogfightSimulation.run()
        save_path: Optional path to save the figure
    """
    log = results['log']
    time = np.array(log['time'])
    blue_pos = np.array(log['blue_pos'])
    red_pos = np.array(log['red_pos'])
    ranges = np.array(log['range'])
    states = log['state']
    detections = np.array(log['detection'])
    kalman_pos = np.array(log['kalman_pos'])
    cmd_vx = np.array(log['cmd_vx'])
    cmd_vz = np.array(log['cmd_vz'])
    cmd_yaw = np.array(log['cmd_yaw_rate'])
    
    # Color mapping for states
    state_colors = {
        'IDLE': '#888888',
        'TAKEOFF': '#FFD700',
        'SEARCH': '#FF8C00',
        'TRACK': '#00BFFF',
        'ENGAGE': '#FF0000',
        'RTL': '#9370DB',
        'COMPLETE': '#32CD32'
    }
    
    fig = plt.figure(figsize=(20, 16))
    fig.suptitle('Autonomous Drone Dogfight Simulation Results', 
                 fontsize=16, fontweight='bold', y=0.98)
    
    # =====================================================
    # Plot 1: 3D Trajectory
    # =====================================================
    ax1 = fig.add_subplot(2, 3, 1, projection='3d')
    ax1.plot(blue_pos[:, 0], blue_pos[:, 1], -blue_pos[:, 2],
             'b-', linewidth=1.5, label='Blue (Hunter)', alpha=0.8)
    ax1.plot(red_pos[:, 0], red_pos[:, 1], -red_pos[:, 2],
             'r-', linewidth=1.5, label='Red (Target)', alpha=0.8)
    
    # Mark start/end positions
    ax1.scatter(*blue_pos[0, :2], -blue_pos[0, 2], c='blue', s=100, marker='^', 
                zorder=5, label='Blue Start')
    ax1.scatter(*red_pos[0, :2], -red_pos[0, 2], c='red', s=100, marker='v', 
                zorder=5, label='Red Start')
    
    # Mark intercept point if achieved
    if results['intercept']:
        idx = np.argmin(ranges)
        ax1.scatter(blue_pos[idx, 0], blue_pos[idx, 1], -blue_pos[idx, 2],
                    c='lime', s=200, marker='*', zorder=10, label='Intercept')
    
    ax1.set_xlabel('North (m)')
    ax1.set_ylabel('East (m)')
    ax1.set_zlabel('Altitude (m)')
    ax1.set_title('3D Engagement Trajectory')
    ax1.legend(fontsize=7, loc='upper right')
    
    # =====================================================
    # Plot 2: Top-Down 2D View
    # =====================================================
    ax2 = fig.add_subplot(2, 3, 2)
    
    # Color trajectory by state
    for i in range(1, len(time)):
        color = state_colors.get(states[i], '#888888')
        ax2.plot(blue_pos[i-1:i+1, 1], blue_pos[i-1:i+1, 0], 
                 color=color, linewidth=1.5, alpha=0.7)
    
    ax2.plot(red_pos[:, 1], red_pos[:, 0], 'r-', linewidth=1.5, 
             alpha=0.6, label='Red (Target)')
    
    # Start markers
    ax2.scatter(blue_pos[0, 1], blue_pos[0, 0], c='blue', s=100, marker='^', 
                zorder=5, label='Blue Start')
    ax2.scatter(red_pos[0, 1], red_pos[0, 0], c='red', s=100, marker='v', 
                zorder=5, label='Red Start')
    
    if results['intercept']:
        idx = np.argmin(ranges)
        ax2.scatter(blue_pos[idx, 1], blue_pos[idx, 0], c='lime', s=200, 
                    marker='*', zorder=10, label='Intercept')
    
    # Legend for state colors
    for state_name, color in state_colors.items():
        if state_name in states:
            ax2.plot([], [], color=color, linewidth=3, label=f'Blue: {state_name}')
    
    ax2.set_xlabel('East (m)')
    ax2.set_ylabel('North (m)')
    ax2.set_title('Top-Down Engagement View')
    ax2.legend(fontsize=6, loc='upper right')
    ax2.set_aspect('equal')
    ax2.grid(True, alpha=0.3)
    
    # =====================================================
    # Plot 3: Range vs Time
    # =====================================================
    ax3 = fig.add_subplot(2, 3, 3)
    ax3.plot(time, ranges, 'k-', linewidth=1.5, label='Range')
    ax3.axhline(y=5.0, color='r', linestyle='--', alpha=0.7, label='Kill Radius (5m)')
    
    # Shade by state
    unique_states = list(dict.fromkeys(states))
    for state_name in unique_states:
        mask = np.array([s == state_name for s in states])
        if np.any(mask):
            color = state_colors.get(state_name, '#888888')
            ax3.fill_between(time, 0, ranges.max() * 1.1, 
                           where=mask, alpha=0.1, color=color)
    
    if results['intercept']:
        ax3.axvline(x=results['intercept_time'], color='g', linestyle=':', 
                    alpha=0.8, label=f'Intercept (t={results["intercept_time"]:.1f}s)')
    
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Range (m)')
    ax3.set_title('Range to Target')
    ax3.legend(fontsize=7)
    ax3.grid(True, alpha=0.3)
    ax3.set_ylim(bottom=0)
    
    # =====================================================
    # Plot 4: FSM State Timeline
    # =====================================================
    ax4 = fig.add_subplot(2, 3, 4)
    state_names = list(state_colors.keys())
    state_indices = {name: i for i, name in enumerate(state_names)}
    
    state_y = [state_indices.get(s, 0) for s in states]
    
    for i in range(1, len(time)):
        color = state_colors.get(states[i], '#888888')
        ax4.barh(state_y[i], time[i] - time[i-1], left=time[i-1], 
                 height=0.8, color=color, alpha=0.8)
    
    ax4.set_yticks(range(len(state_names)))
    ax4.set_yticklabels(state_names, fontsize=8)
    ax4.set_xlabel('Time (s)')
    ax4.set_title('FSM State Timeline')
    ax4.grid(True, axis='x', alpha=0.3)
    
    # Detection overlay
    det_times = time[detections.astype(bool)]
    if len(det_times) > 0:
        ax4.scatter(det_times, [state_indices.get('TRACK', 3)] * len(det_times),
                    c='cyan', s=2, alpha=0.3, label='Detection')
    
    # =====================================================
    # Plot 5: Control Commands
    # =====================================================
    ax5 = fig.add_subplot(2, 3, 5)
    ax5.plot(time, cmd_vx, label='Vx (fwd)', linewidth=1, alpha=0.8)
    ax5.plot(time, cmd_vz, label='Vz (vert)', linewidth=1, alpha=0.8)
    ax5.plot(time, np.degrees(cmd_yaw), label='Yaw Rate (deg/s)', 
             linewidth=1, alpha=0.8)
    
    ax5.set_xlabel('Time (s)')
    ax5.set_ylabel('Command Value')
    ax5.set_title('Control Commands')
    ax5.legend(fontsize=7)
    ax5.grid(True, alpha=0.3)
    
    # =====================================================
    # Plot 6: Altitude Profile
    # =====================================================
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.plot(time, -blue_pos[:, 2], 'b-', linewidth=1.5, label='Blue Altitude')
    ax6.plot(time, -red_pos[:, 2], 'r-', linewidth=1.5, label='Red Altitude')
    ax6.axhline(y=20.0, color='gray', linestyle='--', alpha=0.5, 
                label='Tactical Alt (20m)')
    
    ax6.set_xlabel('Time (s)')
    ax6.set_ylabel('Altitude AGL (m)')
    ax6.set_title('Altitude Profile')
    ax6.legend(fontsize=7)
    ax6.grid(True, alpha=0.3)
    ax6.set_ylim(bottom=0)
    
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"Figure saved to: {save_path}")
    
    plt.show()


def run_batch_scenarios():
    """Run multiple scenarios for validation (Sec 8.1)."""
    print("\n" + "=" * 60)
    print("BATCH SCENARIO TESTING")
    print("=" * 60)
    
    patterns = ['figure8', 'circle', 'random', 'straight', 'evasive']
    results_summary = []
    
    for pattern in patterns:
        print(f"\n--- Scenario: {pattern} ---")
        sim = DogfightSimulation({
            'target_pattern': pattern,
            'max_time': 90.0,
            'red_speed': 6.0,
            'blue_max_speed': 15.0
        })
        result = sim.run(verbose=False)
        
        results_summary.append({
            'pattern': pattern,
            'intercept': result['intercept'],
            'intercept_time': result['intercept_time'],
            'min_range': result['min_range'],
        })
        
        status = "INTERCEPT" if result['intercept'] else "MISS"
        t_str = f"t={result['intercept_time']:.1f}s" if result['intercept'] else "N/A"
        print(f"  Result: {status} | Time: {t_str} | Min Range: {result['min_range']:.2f}m")
    
    # Summary table
    print("\n" + "=" * 60)
    print(f"{'Pattern':<12} {'Result':<10} {'Time':<10} {'Min Range':<10}")
    print("-" * 42)
    for r in results_summary:
        status = "HIT" if r['intercept'] else "MISS"
        t_str = f"{r['intercept_time']:.1f}s" if r['intercept_time'] else "N/A"
        print(f"{r['pattern']:<12} {status:<10} {t_str:<10} {r['min_range']:.2f}m")
    
    intercept_rate = sum(1 for r in results_summary if r['intercept']) / len(results_summary)
    print(f"\nIntercept Success Rate: {intercept_rate*100:.0f}%")
    print("=" * 60)
    
    return results_summary


def main():
    parser = argparse.ArgumentParser(
        description='Autonomous Drone Dogfight Simulation',
        formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument('--pattern', type=str, default='figure8',
                       choices=['figure8', 'circle', 'random', 'straight', 'evasive'],
                       help='Target flight pattern (default: figure8)')
    parser.add_argument('--speed', type=float, default=6.0,
                       help='Target speed in m/s (default: 6.0)')
    parser.add_argument('--time', type=float, default=90.0,
                       help='Max simulation time in seconds (default: 90)')
    parser.add_argument('--nav-constant', type=float, default=4.0,
                       help='PN navigation constant N (default: 4.0)')
    parser.add_argument('--batch', action='store_true',
                       help='Run all scenarios in batch mode')
    parser.add_argument('--save', type=str, default=None,
                       help='Save plot to file path')
    parser.add_argument('--no-plot', action='store_true',
                       help='Skip plotting (text output only)')
    
    args = parser.parse_args()
    
    if args.batch:
        run_batch_scenarios()
        return
    
    # Single scenario
    config = {
        'target_pattern': args.pattern,
        'max_time': args.time,
        'red_speed': args.speed,
        'nav_constant': args.nav_constant,
        'blue_start': [0.0, 0.0, 0.0],
        'red_start': [80.0, 30.0, -20.0],
    }
    
    sim = DogfightSimulation(config)
    results = sim.run(verbose=True)
    
    if not args.no_plot:
        save_path = args.save or os.path.join(
            os.path.dirname(os.path.abspath(__file__)), 'results.png'
        )
        plot_results(results, save_path=save_path)


if __name__ == '__main__':
    main()
