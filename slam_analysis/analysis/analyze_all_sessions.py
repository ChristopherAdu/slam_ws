#!/usr/bin/env python3
"""
Multi-Session SLAM Analysis
Analyzes all SLAM sessions and generates comparative metrics

Author: Christopher Adu
Course: EECE5554 - Robotics Sensing and Navigation
Institution: Northeastern University
Date: December 2025
"""

import sys
import json
from pathlib import Path
import subprocess

# Session paths - use Path to get current user's home directory
from pathlib import Path
import os

HOME = Path.home()
SLAM_WS = HOME / 'slam_ws'

SESSIONS = {
    'session1_welllit': str(SLAM_WS / 'data/session1_welllit/welllit_20251201_025554'),
    'session2_lowlight': str(SLAM_WS / 'data/session2_lowlight/lowlight_20251201_031817'),
    'session3_populated': str(SLAM_WS / 'data/session3_populated/populated_20251201_171814')
}

def main():
    print("="*80)
    print("MULTI-SESSION SLAM ANALYSIS")
    print("="*80)
    print(f"\nAnalyzing {len(SESSIONS)} sessions...\n")
    
    results = {}
    
    for session_name, session_path in SESSIONS.items():
        print(f"\n{'='*80}")
        print(f"Processing: {session_name}")
        print(f"{'='*80}\n")
        
        # Check if session exists
        if not Path(session_path).exists():
            print(f"WARNING: Session path does not exist: {session_path}")
            print(f"Skipping {session_name}...")
            continue
        
        # Run slam_analyzer.py for this session
        analyzer_script = SLAM_WS / 'slam_analysis/analysis/slam_analyzer.py'
        output_dir = SLAM_WS / 'slam_analysis/analysis' / f'results_{session_name}'
        
        cmd = [
            'python3',
            str(analyzer_script),
            session_path,
            '--output',
            str(output_dir)
        ]
        
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
            
            if result.returncode == 0:
                print(f"SUCCESS: {session_name} analyzed")
                print(result.stdout)
                
                # Load results
                results_file = output_dir / f'{Path(session_path).name}_analysis_results.json'
                if results_file.exists():
                    with open(results_file, 'r') as f:
                        results[session_name] = json.load(f)
            else:
                print(f"ERROR analyzing {session_name}:")
                print("STDOUT:", result.stdout)
                print("STDERR:", result.stderr)
                print("Return code:", result.returncode)
                
        except subprocess.TimeoutExpired:
            print(f"TIMEOUT: {session_name} analysis took too long")
        except Exception as e:
            print(f"ERROR: {e}")
    
    # Generate comparative report
    print(f"\n{'='*80}")
    print("GENERATING COMPARATIVE REPORT")
    print(f"{'='*80}\n")
    
    generate_comparative_report(results)
    
    print(f"\n{'='*80}")
    print("MULTI-SESSION ANALYSIS COMPLETE")
    print(f"{'='*80}\n")


def generate_comparative_report(results):
    """Generate comparative analysis report"""
    
    analysis_dir = SLAM_WS / 'slam_analysis/analysis'
    report_file = analysis_dir / 'comparative_results.txt'
    
    with open(report_file, 'w') as f:
        f.write("="*80 + "\n")
        f.write("COMPARATIVE SLAM ANALYSIS REPORT\n")
        f.write("="*80 + "\n\n")
        
        # Session summary table
        f.write("SESSION SUMMARY\n")
        f.write("-"*80 + "\n\n")
        
        f.write(f"{'Session':<20} {'Duration (s)':>15} {'Distance (m)':>15} {'Drift (cm)':>15}\n")
        f.write("-"*80 + "\n")
        
        for session_name, data in results.items():
            if 'metrics' in data:
                metrics = data['metrics']
                duration = metrics.get('odometry', {}).get('duration', 0)
                distance = metrics.get('odometry', {}).get('total_distance', 0)
                drift = metrics.get('drift', {}).get('drift_2d', 0) * 100  # Convert to cm
                
                f.write(f"{session_name:<20} {duration:>15.1f} {distance:>15.2f} {drift:>15.2f}\n")
        
        f.write("\n" + "="*80 + "\n\n")
        
        # Sensor frequency comparison
        f.write("SENSOR FREQUENCY COMPARISON\n")
        f.write("-"*80 + "\n\n")
        
        for session_name, data in results.items():
            f.write(f"\n{session_name}:\n")
            if 'metrics' in data and 'sensor_frequencies' in data['metrics']:
                freqs = data['metrics']['sensor_frequencies']
                for sensor, stats in freqs.items():
                    f.write(f"  {sensor:<20} {stats['mean_frequency']:>10.2f} Hz\n")
        
        f.write("\n" + "="*80 + "\n")
    
    print(f"Comparative report saved to: {report_file}")
    
    # Also save as JSON
    json_file = analysis_dir / 'comparative_results.json'
    with open(json_file, 'w') as f:
        json.dump(results, f, indent=2)
    
    print(f"Comparative data saved to: {json_file}")


if __name__ == '__main__':
    main()
