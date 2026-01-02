/**
 * Signup Modal Component
 *
 * Modal dialog for new user registration with email, password, name, and hardware profile.
 */

import React, { useState } from 'react';
import { useAuth } from '../../context/AuthContext';
import styles from './AuthModal.module.css';

interface SignupModalProps {
  isOpen: boolean;
  onClose: () => void;
  onSwitchToLogin: () => void;
}

const SignupModal: React.FC<SignupModalProps> = ({ isOpen, onClose, onSwitchToLogin }) => {
  const { signup, error, clearError } = useAuth();
  const [email, setEmail] = useState('');
  const [password, setPassword] = useState('');
  const [name, setName] = useState('');
  const [hardwareProfile, setHardwareProfile] = useState<'rtx' | 'jetson'>('rtx');
  const [loading, setLoading] = useState(false);

  const handleSubmit = async (e: React.FormEvent) => {
    e.preventDefault();

    // Basic validation
    if (password.length < 8) {
      alert('Password must be at least 8 characters long');
      return;
    }

    setLoading(true);
    clearError();

    try {
      await signup(email, password, name, hardwareProfile);
      // Success - close modal
      onClose();
      setEmail('');
      setPassword('');
      setName('');
      setHardwareProfile('rtx');
    } catch (err) {
      // Error is handled by AuthContext
    } finally {
      setLoading(false);
    }
  };

  const handleClose = () => {
    clearError();
    setEmail('');
    setPassword('');
    setName('');
    setHardwareProfile('rtx');
    onClose();
  };

  if (!isOpen) return null;

  return (
    <div className={styles.modalOverlay} onClick={handleClose}>
      <div className={styles.modalContent} onClick={(e) => e.stopPropagation()}>
        <button className={styles.closeButton} onClick={handleClose}>
          &times;
        </button>

        <h2 className={styles.title}>Create Account</h2>
        <p className={styles.subtitle}>Start your Physical AI journey</p>

        {error && (
          <div className={styles.errorBox}>
            {error}
          </div>
        )}

        <form onSubmit={handleSubmit} className={styles.form}>
          <div className={styles.formGroup}>
            <label htmlFor="name">Full Name</label>
            <input
              type="text"
              id="name"
              value={name}
              onChange={(e) => setName(e.target.value)}
              placeholder="John Doe"
              required
              disabled={loading}
            />
          </div>

          <div className={styles.formGroup}>
            <label htmlFor="email">Email</label>
            <input
              type="email"
              id="email"
              value={email}
              onChange={(e) => setEmail(e.target.value)}
              placeholder="your@email.com"
              required
              disabled={loading}
            />
          </div>

          <div className={styles.formGroup}>
            <label htmlFor="password">Password</label>
            <input
              type="password"
              id="password"
              value={password}
              onChange={(e) => setPassword(e.target.value)}
              placeholder="At least 8 characters"
              required
              minLength={8}
              disabled={loading}
            />
            <small className={styles.hint}>Minimum 8 characters</small>
          </div>

          <div className={styles.formGroup}>
            <label>Hardware Profile</label>
            <div className={styles.radioGroup}>
              <label className={styles.radioLabel}>
                <input
                  type="radio"
                  value="rtx"
                  checked={hardwareProfile === 'rtx'}
                  onChange={(e) => setHardwareProfile(e.target.value as 'rtx' | 'jetson')}
                  disabled={loading}
                />
                <span>NVIDIA RTX (Desktop/Cloud GPU)</span>
              </label>
              <label className={styles.radioLabel}>
                <input
                  type="radio"
                  value="jetson"
                  checked={hardwareProfile === 'jetson'}
                  onChange={(e) => setHardwareProfile(e.target.value as 'rtx' | 'jetson')}
                  disabled={loading}
                />
                <span>Jetson (Embedded/Edge Device)</span>
              </label>
            </div>
          </div>

          <button
            type="submit"
            className={styles.submitButton}
            disabled={loading}
          >
            {loading ? 'Creating account...' : 'Sign Up'}
          </button>
        </form>

        <div className={styles.footer}>
          <p>
            Already have an account?{' '}
            <button
              type="button"
              className={styles.linkButton}
              onClick={onSwitchToLogin}
            >
              Login
            </button>
          </p>
        </div>
      </div>
    </div>
  );
};

export default SignupModal;
